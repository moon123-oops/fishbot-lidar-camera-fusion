#!/usr/bin/env python3
import argparse
import json
import sqlite3
import statistics
import sys
from copy import deepcopy
from pathlib import Path
from time import perf_counter

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Image
from ultralytics import YOLO
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

import os
from ament_index_python.packages import get_package_prefix


def default_weights():
    prefix = Path(get_package_prefix('fishbot_person'))
    install = prefix.parent if prefix.name == 'fishbot_person' else prefix
    return str(install.parent / 'models' / 'yolov8n.pt')


WEIGHTS = os.environ.get('FISHBOT_WEIGHTS') or default_weights()
TOPIC = '/fishbot_camera_raw'


def make_boxes(header, rows):
    header = deepcopy(header)
    header.frame_id = 'camera_optical_upright'
    out = Detection2DArray(header=header)
    for x1, y1, x2, y2, score in rows:
        det = Detection2D(header=header)
        det.bbox.center.position.x = (x1 + x2) / 2
        det.bbox.center.position.y = (y1 + y2) / 2
        det.bbox.size_x = float(x2 - x1)
        det.bbox.size_y = float(y2 - y1)
        label = ObjectHypothesisWithPose()
        label.hypothesis.class_id = 'person'
        label.hypothesis.score = float(score)
        det.results.append(label)
        out.detections.append(det)
    return out


class Detector:
    def __init__(self, weights, conf):
        path = Path(weights).expanduser()
        if not path.is_file():
            raise FileNotFoundError(path)
        self.model = YOLO(str(path))
        if self.model.names[0] != 'person':
            raise ValueError('Expected class 0 = person')
        self.conf = conf
        self.bridge = CvBridge()

    def detect(self, msg):
        if (msg.width, msg.height) != (480, 320):
            raise ValueError('Expected 480x320 raw input')
        raw = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        upright = cv2.rotate(raw, cv2.ROTATE_180)
        start = perf_counter()
        result = self.model.predict(upright, classes=[0], conf=self.conf,
                                    imgsz=480, device='cpu', verbose=False)[0]
        ms = (perf_counter() - start) * 1000
        rows = [box.xyxy[0].tolist() + [box.conf.item()] for box in result.boxes]
        return make_boxes(msg.header, rows), result.plot(), rows, ms


class PersonNode(Node):
    def __init__(self):
        super().__init__('person_node')
        self.detector = Detector(self.declare_parameter('weights', WEIGHTS).value,
                                 self.declare_parameter('conf', 0.35).value)
        self.boxes = self.create_publisher(Detection2DArray, '/fusion/person_boxes', 3)
        self.preview = self.create_publisher(Image, '/fusion/person_image', 3)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, TOPIC, self.callback, qos)

    def callback(self, msg):
        try:
            boxes, image, rows, ms = self.detector.detect(msg)
        except ValueError as err:
            self.get_logger().error(str(err), throttle_duration_sec=2.0)
            return
        self.boxes.publish(boxes)
        preview = self.detector.bridge.cv2_to_imgmsg(image, 'bgr8')
        preview.header = boxes.header
        self.preview.publish(preview)
        self.get_logger().info(f'CPU predict={ms:.1f} ms xyxy+score={rows}',
                               throttle_duration_sec=1.0)


def offline():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bag', type=Path, required=True)
    parser.add_argument('--weights', default=WEIGHTS)
    parser.add_argument('--conf', type=float, default=0.35)
    parser.add_argument('--step', type=int, default=10)
    parser.add_argument('--out', type=Path, default=Path('person_results'))
    args = parser.parse_args()
    if args.step < 1:
        parser.error('step must be positive')
    files = sorted(args.bag.glob('*.db3')) if args.bag.is_dir() else [args.bag]
    if not files:
        parser.error('No .db3 files found')
    detector = Detector(args.weights, args.conf)
    args.out.mkdir(parents=True, exist_ok=False)
    times, hits = [], 0
    query = ('SELECT messages.data FROM messages JOIN topics ON topics.id=messages.topic_id '
             'WHERE topics.name=? ORDER BY messages.timestamp')
    with (args.out / 'frames.jsonl').open('w') as log:
        for path in files:
            db = sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True)
            try:
                for i, (data,) in enumerate(db.execute(query, (TOPIC,))):
                    if i % args.step:
                        continue
                    msg = deserialize_message(data, Image)
                    boxes, image, rows, ms = detector.detect(msg)
                    check = deserialize_message(serialize_message(boxes), Detection2DArray)
                    assert check.header.stamp == msg.header.stamp and len(check.detections) == len(rows)
                    hits += int(bool(rows))
                    times.append(ms)
                    name = f'{path.stem}_{i:05d}.jpg'
                    if not cv2.imwrite(str(args.out / name), image):
                        raise IOError(name)
                    stamp = msg.header.stamp
                    info = dict(image=name, stamp_ns=stamp.sec*10**9+stamp.nanosec,
                                person_xyxy_score=rows, predict_ms=ms)
                    print(json.dumps(info), file=log)
                    print(name, rows, round(ms, 1), 'ms')
            finally:
                db.close()
    if not times:
        raise RuntimeError('Missing images on ' + TOPIC)
    print('CPU imgsz=480 frames=', len(times), 'frames with detections=', hits)
    if len(times) > 1:
        print('median predict ms excluding first frame=', statistics.median(times[1:]))


if __name__ == '__main__':
    if '--bag' in sys.argv:
        offline()
    else:
        rclpy.init()
        node = PersonNode()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
