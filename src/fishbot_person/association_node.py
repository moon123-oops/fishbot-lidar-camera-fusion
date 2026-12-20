#!/usr/bin/env python3
from collections import OrderedDict, deque
from math import isfinite, nan
from statistics import median
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.optimize import linear_sum_assignment
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray
from lidar_camera_fusion.msg import ClusterFrame, TargetFrame, PersonMatch


def stamp(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


def near_leg_pair(cluster, inside, ratio, offset, mid, spread):
    """Allow a close, centered, non-flat return that may contain both legs."""
    if not (0.26 < cluster.width <= 0.35 and mid <= 1.5 and len(inside) >= 10
            and ratio >= 0.85 and offset <= 0.15 and spread <= 0.22):
        return False
    # Orthogonal RMS distance to the best-fit line in laser coordinates (metres).
    xy = np.array([(p.x, p.y) for p in inside])
    singular = np.linalg.svd(xy - xy.mean(axis=0), compute_uv=False)
    return singular[-1] / np.sqrt(len(xy)) >= 0.010


def candidate(box, cluster, points):
    left, top, right, bottom = box
    w = right - left
    q = [p for p in points if left <= p.u <= right and top <= p.v <= bottom]
    if not q:
        return None
    ratio = len(q) / len(points)
    offset = abs(median(p.u for p in q) - (left+right)/2) / w
    ranges = [p.range for p in q]
    spread = max(ranges) - min(ranges)
    mid = median(ranges)
    score = .45*ratio + .35*max(0, 1-2*offset) + .20*min(1, len(q)/6)
    reason = 'eligible'
    if len(q) < 3:
        reason = 'few_points'
    elif cluster.width > .26 and not near_leg_pair(cluster, q, ratio, offset, mid, spread):
        reason = 'wide_surface'
    elif ratio < .55:
        reason = 'low_overlap'
    elif spread > .40:
        reason = 'depth_spread'
    elif median(p.v for p in q) < top + .52*(bottom-top):
        reason = 'above_legs'
    elif offset > .45 or score <= .55:
        reason = 'off_center'
    elif len(q) <= 4 and offset > (.22 if mid >= 3.0 else .28):
        reason = 'sparse_edge'
    return dict(id=cluster.id, inside=len(q), visible=len(points), ratio=ratio,
                offset=offset, spread=spread, score=score, width=cluster.width,
                span=max(p.u for p in q)-min(p.u for p in q), median=mid, reason=reason, point=min(q,key=lambda p:abs(p.range-mid)))


def box_iou(a, b):
    x = max(0., min(a[2], b[2])-max(a[0], b[0]))
    y = max(0., min(a[3], b[3])-max(a[1], b[1]))
    union = (a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1])-x*y
    return x*y / max(1., union)


class History:
    """Short-lived geometric evidence. Cluster IDs are local to a single frame."""
    def __init__(self, stationary=False):
        self.stationary = stationary
        self.beams = {}
        self.previous = []
        self.last = None

    def begin(self, frame):
        now = stamp(frame.image_header) * 1e-9
        if self.last is not None and (now <= self.last or now-self.last > 1.5):
            self.previous.clear()
            self.beams.clear()
        self.last = now
        self.previous = [r for r in self.previous if now-r[0] <= .65]

    def background(self, points):
        if not self.stationary or len(points) < 3:
            return False
        votes = 0
        for p in points:
            hits = [t for t, r in self.beams.get(p.scan_index, ())
                    if self.last-t <= 25 and abs(r-p.range) <= .045]
            if len(hits) >= 5 and hits[-1]-hits[0] >= .5:
                votes += 1
        return votes >= .70*len(points)

    def gate(self, box, groups, options):
        nearby = [(t, r) for t, b, r in self.previous if box_iou(box, b) >= .55]
        x, y, right, bottom = box
        for a in options:
            if a['reason'] not in ('eligible', 'sparse_edge'):
                continue
            inside = [p for p in groups[a['id']][1]
                      if x <= p.u <= right and y <= p.v <= bottom]
            if self.background(inside):
                a['reason'] = 'background'
            elif len(nearby) == 1:
                t, r = nearby[0]
                if abs(a['median']-r) > .45 + 1.8*(self.last-t):
                    a['reason'] = 'depth_jump'
                elif (a['reason'] == 'sparse_edge' and self.last-t <= .3
                      and abs(a['median']-r) <= .18 and a['offset'] <= .35):
                    a['reason'] = 'eligible'

    def merge_split(self, out, details):
        # Only collapse two cropped fragments when a recent single person supports the union.
        if len(out.targets) != 2 or len(self.previous) != 1:
            return
        a, b = out.targets
        l, r = sorted((a.xyxy, b.xyxy), key=lambda box: box[0])
        union = [l[0], min(l[1],r[1]), max(l[2],r[2]), max(l[3],r[3])]
        _, old, distance = self.previous[0]
        if (max(l[1],r[1]) > 6 or min(l[3],r[3]) < 190 or abs(l[3]-r[3]) > 35
                or union[2]-union[0] < 155 or box_iou(old,union) < .68
                or distance > 1.85):
            return
        if a.matched and b.matched:
            if (max(a.range_m,b.range_m) > 1.90 or min(a.inside,b.inside) < 5
                    or abs(a.range_m-b.range_m) > .46
                    or np.hypot(a.x_m-b.x_m,a.y_m-b.y_m) > .56
                    or not -.36*min(l[2]-l[0],r[2]-r[0]) <= r[0]-l[2] <= 12):
                return
            keep = 0 if a.range_m <= b.range_m else 1
        elif a.matched != b.matched:
            keep = 0 if a.matched else 1
            big, small = out.targets[keep], out.targets[1-keep]
            if (big.range_m > 1.5 or big.inside < 10 or small.matched
                    or box_iou(big.xyxy,union) < .92
                    or not any(c['id']==big.cluster_id and c['inside']>=4
                               for c in details[1-keep]['candidates'])):
                return
        else:
            return
        out.targets[keep].xyxy = union
        details[keep]['merged_box'] = union
        details[keep]['merged_from'] = [a.detection_index,b.detection_index]
        details[keep]['other_fragment'] = details[1-keep]
        del out.targets[1-keep]
        del details[1-keep]

    def finish(self, out, details, groups):
        if self.stationary and out.targets:
            for _, points in groups.values():
                for p in points:
                    if not any(t.xyxy[0]-4 <= p.u <= t.xyxy[2]+4 for t in out.targets):
                        self.beams.setdefault(p.scan_index, deque(maxlen=100)).append(
                            (self.last, p.range))
        self.merge_split(out, details)
        good = [(self.last, list(t.xyxy), t.range_m) for t in out.targets if t.matched]
        if good:
            self.previous = good


def associate(frame, boxes, history=None):
    if frame.image_header != boxes.header or frame.header.frame_id != 'laser_link':
        raise ValueError('Image header or laser frame mismatch')
    if abs(stamp(frame.image_header)-stamp(frame.header)) > 50_000_000:
        raise ValueError('Scan and image differ by over 50 ms')
    if history is not None:
        history.begin(frame)
    out = TargetFrame(header=frame.header, image_header=frame.image_header,
                      frame_index=frame.frame_index)
    groups = {}
    for c in frame.clusters:
        p = [x for x in c.points if x.visible and x.range>0 and
             all(map(isfinite,(x.u,x.v,x.x,x.y,x.range)))]
        if p:
            groups[c.id] = (c,p)
    details = []
    for i,d in enumerate(boxes.detections):
        h = next((r.hypothesis for r in d.results if r.hypothesis.class_id=='person'),None)
        if h is None:
            continue
        b = d.bbox
        x,y = b.center.position.x,b.center.position.y
        w,l = b.size_x,b.size_y
        box = [x-w/2,y-l/2,x+w/2,y+l/2]
        if w<=0 or l<=0 or not all(map(isfinite,box)):
            continue
        t = PersonMatch(detection_index=i,label='person',confidence=h.score,xyxy=box,
                        cluster_id=-1,range_m=nan,x_m=nan,y_m=nan)
        options = [a for g in groups.values() if (a:=candidate(box,*g))]
        if history is not None:
            history.gate(box, groups, options)
        # Large foreground surfaces can hide both legs. Do not assign a farther return.
        blockers = [a['median'] for a in options if a['reason'] in ('wide_surface','background')
                    and a['inside']>=4 and a['span']>=.30*w]
        for a in options:
            if a['reason']=='eligible' and blockers and a['median']>=min(blockers)-.08:
                a['reason']='occluded'
        valid = sorted((a for a in options if a['reason']=='eligible'),
                       key=lambda a:-a['score'])
        if len(valid)>1 and valid[0]['score']-valid[1]['score']<.08 and abs(
                valid[0]['median']-valid[1]['median'])>.35:
            for a in valid:
                a['reason']='ambiguous'
            valid=[]
        best = max(options,key=lambda a:a['inside'],default=None)
        t.reason = 'conflict' if valid else ('no_overlap' if not best else best['reason'])
        if not valid and any(a['reason']=='ambiguous' for a in options):
            t.reason='ambiguous'
        if best:
            t.inside,t.visible=best['inside'],best['visible']
        out.targets.append(t)
        details.append(dict(box=box,confidence=h.score,candidates=options))

    ids = list(groups)
    n = len(details)
    cost = np.ones((n,len(ids)+n))
    cost[:,len(ids):] = .45
    for i,row in enumerate(details):
        for a in row['candidates']:
            if a['reason']=='eligible':
                cost[i,ids.index(a['id'])] = 1-a['score']
    for i,j in zip(*linear_sum_assignment(cost)):
        if j>=len(ids):
            continue
        t = out.targets[i]
        a = next(a for a in details[i]['candidates'] if a['id']==ids[j])
        p = a['point']
        t.cluster_id,t.matched,t.reason = a['id'],True,'matched'
        t.inside,t.visible = a['inside'],a['visible']
        t.association_score = a['score']
        t.range_m,t.x_m,t.y_m = p.range,p.x,p.y
    for t,row in zip(out.targets,details):
        row.update(reason=t.reason,cluster=t.cluster_id,range_m=t.range_m if t.matched else None)
        for a in row['candidates']:
            a.pop('point')
    if history is not None:
        history.finish(out, details, groups)
    return out,details


def render(image,frame,out):
    green,amber=(98,240,92),(0,190,255)
    selected={t.cluster_id for t in out.targets if t.matched}
    for c in frame.clusters:
        for p in c.points:
            if p.visible and isfinite(p.u) and isfinite(p.v):
                xy=(round(p.u),round(p.v))
                cv2.circle(image,xy,3,(16,22,25),-1)
                cv2.circle(image,xy,2,green if c.id in selected else (245,210,85),-1)
    for i,t in enumerate(out.targets):
        x,y,r,b=map(round,t.xyxy)
        color=green if t.matched else amber
        cv2.rectangle(image,(x,y),(r,b),color,2)
        result=f'C{t.cluster_id} {t.range_m:.2f}m' if t.matched else '-- '+t.reason
        label=f'person {t.confidence:.2f}  {result}  {t.inside}/{t.visible}'
        width=cv2.getTextSize(label,0,.41,1)[0][0]+10
        u=max(0,min(x,480-width))
        v=18+i*21
        cv2.rectangle(image,(u,v-17),(u+width,v+1),(20,25,31),-1)
        cv2.putText(image,label,(u+4,v-4),0,.41,color,1,cv2.LINE_AA)
    if not out.targets:
        cv2.putText(image,'No person detection',(8,22),0,.5,amber,1,cv2.LINE_AA)
    return image


class Association(Node):
    def __init__(self):
        super().__init__('association_node')
        self.bridge=CvBridge()
        self.targets=self.create_publisher(TargetFrame,'/fusion/targets',5)
        self.preview=self.create_publisher(Image,'/fusion/association_image',3)
        self.history = History(self.declare_parameter('stationary',False).value)
        self.pending=OrderedDict()
        for name,kind in [('clusters',ClusterFrame),('person_boxes',Detection2DArray),
                          ('raw',Image)]:
            topic='/fishbot_camera_raw' if name=='raw' else '/fusion/'+name
            self.create_subscription(kind,topic,
                                     lambda m,key=name:self.receive(key,m),qos_profile_sensor_data if name=='raw' else 10)

    def receive(self,key,msg):
        header=msg.image_header if key=='clusters' else msg.header
        k=stamp(header)
        row=self.pending.setdefault(k,{})
        row[key]=msg
        if len(self.pending)>45:
            self.pending.popitem(last=False)
        if 'clusters' not in row or 'person_boxes' not in row:
            return
        if 'result' not in row:
            try:
                row['result'],_=associate(row['clusters'],row['person_boxes'],self.history)
            except ValueError as err:
                self.pending.pop(k,None)
                self.get_logger().warning(str(err),throttle_duration_sec=2.)
                return
            self.targets.publish(row['result'])
        if 'raw' in row:
            self.pending.pop(k,None)
            if (row['raw'].width,row['raw'].height)!=(480,320):
                return
            im=cv2.rotate(self.bridge.imgmsg_to_cv2(row['raw'],'bgr8'),cv2.ROTATE_180)
            view=render(im,row['clusters'],row['result'])
            preview=self.bridge.cv2_to_imgmsg(view,'bgr8')
            preview.header=row['result'].image_header
            self.preview.publish(preview)


def main():
    rclpy.init()
    node=Association()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
