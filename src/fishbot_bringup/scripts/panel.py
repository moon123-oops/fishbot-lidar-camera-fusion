#!/usr/bin/env python3
"""FishBot desktop console. Own only processes started by this window."""
import math
import os
import pty
import re
import signal
import subprocess as sp
import sys
import tempfile
import threading
import time
from pathlib import Path

from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W

SERIAL = Path('/tmp/tty_laser')
AGENT = 'registry.cn-hangzhou.aliyuncs.com/fishros/micro-ros-agent:humble'
COMMANDS = {
    'tf': ['ros2','launch','fishbot_bringup','tf.launch.py'],
    'cam': ['ros2','run','fishbot_camera','camera_driver'],
    'tcp': ['ros2','run','ros_serial2wifi','tcp_server','--ros-args','-p','serial_port:='+str(SERIAL)],
    'lidar': ['ros2','launch','ydlidar','ydlidar_launch.py'],
    'yaw': ['ros2','run','fishbot_bringup','laser_yaw'],
    'fusion': ['ros2','launch','fishbot_person','association.launch.py'],
}
NAMES = dict(tf='TF',cam='相机',tcp='串口',lidar='雷达',yaw='偏航校正',base='底盘',fusion='融合')
ORDER = ('fusion','yaw','lidar','tcp','cam','base','tf')
clock = time.monotonic


def docker_run(cid):
    return ['docker','run','-it','--rm','--cidfile',str(cid),'-v','/dev:/dev',
            '-v','/dev/shm:/dev/shm','--privileged','--net=host',AGENT,
            'udp4','--port','8888','-v6']


class Process:
    def __init__(self, args, tty, emit):
        self.deadline = None
        self.force = False
        self.is_launch = args[:2] == ['ros2', 'launch']
        env = dict(os.environ, PYTHONUNBUFFERED='1', RCUTILS_COLORIZED_OUTPUT='0',
                   RCUTILS_LOGGING_BUFFERED_STREAM='0')
        if tty:
            master, slave = pty.openpty()
            try:
                self.p = sp.Popen(args, stdin=slave, stdout=slave, stderr=slave,
                                  start_new_session=True, env=env)
            except Exception:
                os.close(master)
                raise
            finally:
                os.close(slave)
            stream = os.fdopen(master, 'rb')
        else:
            self.p = sp.Popen(args, stdin=sp.DEVNULL, stdout=sp.PIPE, stderr=sp.STDOUT,
                              start_new_session=True, env=env)
            stream = self.p.stdout
        def read():
            try:
                with stream:
                    for line in stream:
                        text = line.decode(errors='replace').strip()
                        if text:
                            emit(self.p.pid, text[:1000])
            except (OSError, RuntimeError):
                pass
        threading.Thread(target=read, daemon=True).start()

    def send(self, sig):
        try:
            if self.is_launch and sig == signal.SIGINT:
                self.p.send_signal(sig)
            else:
                os.killpg(self.p.pid, sig)
        except ProcessLookupError:
            pass


class Supervisor(C.QObject):
    output = C.pyqtSignal(str, int, str)
    log = C.pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.jobs = {}
        self.errors = set()
        self.want_fusion = False
        self.connected = False
        self.tmp = tempfile.TemporaryDirectory(prefix='fishbot-')
        self.cid = Path(self.tmp.name)/'agent.id'
        self.stopper = None
        self.output.connect(self.line)

    def active(self, key):
        return key in self.jobs and self.jobs[key].deadline is None

    def start(self, key):
        if key in self.jobs:
            return
        try:
            if key == 'tcp':
                self.errors.difference_update(('yaw','lidar'))
                self.connected = False
                if os.path.lexists(SERIAL):
                    if (SERIAL.is_symlink() and re.fullmatch(r'/dev/pts/\d+', os.readlink(SERIAL))
                            and not SERIAL.exists() and SERIAL.lstat().st_uid == os.getuid()):
                        SERIAL.unlink()
                    else:
                        raise RuntimeError('/tmp/tty_laser 已存在，请检查是否已启动串口服务')
            if key == 'base':
                if self.stopper and self.stopper.poll() is None:
                    raise RuntimeError('请等待容器停止')
                self.cid.unlink(missing_ok=True)
                args = docker_run(self.cid)
            else:
                args = COMMANDS[key].copy()
                if key == 'fusion':
                    args.append('stationary:=false')
            self.jobs[key] = Process(args, key=='base',
                                     lambda pid, msg: self.output.emit(key,pid,msg))
            self.errors.discard(key)
            self.log.emit('启动 '+NAMES[key]+'  ·  '+' '.join(args))
        except (OSError, RuntimeError) as e:
            self.errors.add(key)
            if key in ('cam','tcp','yaw','lidar'):
                self.want_fusion = False
            self.log.emit(NAMES[key]+'启动失败  '+str(e))

    def line(self, key, pid, msg):
        if key not in self.jobs or self.jobs[key].p.pid != pid:
            return
        if 'KeyboardInterrupt' in msg and not self.active(key):
            return
        if key=='tcp' and self.active('tcp'):
            if '连接已建立' in msg:
                self.connected = True
                self.start_driver()
            elif '等待接受连接' in msg:
                self.connected = False
        if 'process has died' in msg or 'exited with code' in msg:
            if self.active(key):
                self.errors.add(key)
                self.stop(key)
        if 'points=' not in msg and '平均帧率' not in msg and 'predict=' not in msg:
            self.log.emit(NAMES[key]+'  '+msg)

    def start_driver(self):
        if self.connected and self.active('tcp') and SERIAL.exists():
            self.start('lidar')
            if self.active('lidar'):
                self.start('yaw')
            self.try_fusion()

    def try_fusion(self):
        if self.want_fusion and all(self.active(k) for k in ('cam','tcp','lidar','yaw')):
            self.start('fusion')
            self.want_fusion = False

    def all(self):
        self.want_fusion = True
        for key in ('tf','cam','base','tcp'):
            self.start(key)
        self.start_driver()
        self.try_fusion()

    def stop(self, key):
        if not self.active(key):
            return
        job = self.jobs[key]
        job.deadline = clock()+3
        self.log.emit('正在停止 '+NAMES[key])
        if key=='base' and self.cid.is_file():
            cid = self.cid.read_text().strip()
            if re.fullmatch('[a-f0-9]{64}',cid):
                try:
                    self.stopper = sp.Popen(['docker','stop','-t','2',cid],
                                            stdout=sp.DEVNULL,stderr=sp.STDOUT)
                    job.deadline = clock()+5
                    return
                except OSError as err:
                    self.log.emit(str(err))
        job.send(signal.SIGINT)

    def stop_group(self, key):
        if key in ('cam','tcp','fusion'):
            self.want_fusion = False
            self.stop('fusion')
        if key=='tcp':
            self.connected = False
            self.stop('yaw')
            self.stop('lidar')
        self.stop(key)

    def shutdown(self):
        self.want_fusion = False
        for key in ORDER:
            self.stop(key)

    def poll(self):
        for key,job in list(self.jobs.items()):
            code = job.p.poll()
            if code is not None:
                del self.jobs[key]
                job.send(signal.SIGKILL)
                if job.deadline is None:
                    self.log.emit(f'{NAMES[key]} 意外退出，返回码 {code}')
                    self.errors.add(key)
                    if key in ('tcp','lidar','yaw'):
                        self.stop_group('tcp')
                    elif key=='cam':
                        self.stop_group('cam')
                else:
                    self.log.emit(NAMES[key]+' 已停止')
                if key=='tcp' and SERIAL.is_symlink() and not SERIAL.exists():
                    if SERIAL.lstat().st_uid==os.getuid() and re.fullmatch(r'/dev/pts/\d+',os.readlink(SERIAL)):
                        SERIAL.unlink(missing_ok=True)
            elif job.deadline and clock() > job.deadline:
                job.send(signal.SIGKILL if job.force else signal.SIGTERM)
                job.force = True
                job.deadline = clock()+1
        if self.stopper and self.stopper.poll() is not None:
            if self.stopper.returncode:
                self.log.emit('Docker 停止请求失败，请用 docker ps 核对底盘容器')
            self.stopper = None


class View(W.QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(390,248)
        self.image = None
        self.scan = None

    def paintEvent(self,event):
        p = G.QPainter(self)
        p.setRenderHint(G.QPainter.Antialiasing)
        p.fillRect(self.rect(),G.QColor('#0e1d30'))
        w,h = self.width(),self.height()
        if self.image is not None:
            im = self.image.scaled(w,h,C.Qt.KeepAspectRatio,C.Qt.SmoothTransformation)
            p.drawImage((w-im.width())//2,(h-im.height())//2,im)
            return
        p.translate(w/2,h/2)
        radius = min(w,h)*.42
        p.setPen(G.QColor('#25405a'))
        for i in range(1,5):
            p.drawEllipse(C.QPointF(0,0),radius*i/4,radius*i/4)
        for i in range(6):
            p.drawLine(C.QLineF(-radius,0,radius,0))
            p.rotate(30)
        p.rotate(180)
        if self.scan:
            p.setPen(G.QPen(G.QColor('#56dfba'),3))
            for i,r in enumerate(self.scan.ranges):
                if self.scan.range_min <= r <= min(6., self.scan.range_max):
                    a = self.scan.angle_min + i*self.scan.angle_increment
                    p.drawPoint(C.QPointF(-math.sin(a)*r*radius/6,-math.cos(a)*r*radius/6))
            p.setPen(G.QColor('#bdd4ea'))
            p.drawText(int(-w/2+15),int(h/2-12),'↑ 车头     6 m')
        else:
            p.setPen(G.QColor('#bed3e7'))
            p.drawText(C.QRectF(-160,-18,320,36),C.Qt.AlignCenter,'等待传感器数据')


class Monitor:
    def __init__(self):
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from sensor_msgs.msg import Image, LaserScan
        from nav_msgs.msg import Odometry
        from tf2_msgs.msg import TFMessage
        self.node = rclpy.create_node('fishbot_panel')
        self.time = {}
        self.frames = {}
        qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for key,typ,topic in [('cam',Image,'/fishbot_camera_raw'),('lidar',LaserScan,'/scan'),
                              ('yaw',LaserScan,'/scan_corrected'),('base',Odometry,'/odom'),
                              ('tf',TFMessage,'/tf_static'),('odom_tf',TFMessage,'/tf'),
                              ('fusion',Image,'/fusion/association_image')]:
            self.node.create_subscription(typ, topic, lambda msg,k=key:self.recv(k,msg),
                                          latched if key=='tf' else qos)

    def recv(self,key,msg):
        if key in ('tf','odom_tf'):
            children = ('laser_link',) if key=='tf' else ('base_link','base_footprint')
            if not any(t.child_frame_id.lstrip('/') in children for t in msg.transforms):
                return
        self.time[key] = clock()
        if key in ('cam','fusion') and msg.encoding in ('bgr8','rgb8'):
            im = G.QImage(bytes(msg.data), msg.width,msg.height,msg.step,G.QImage.Format_RGB888).copy()
            if msg.encoding=='bgr8':
                im = im.rgbSwapped()
            self.frames[key] = im.mirrored(True,True) if key=='cam' else im
        elif key in ('lidar','yaw'):
            self.frames[key] = msg

    def recent(self,key):
        return key in self.time and (key=='tf' or clock()-self.time[key]<2.)


class Panel(W.QWidget):
    def __init__(self, supervisor, monitor):
        super().__init__()
        self.s,self.m = supervisor,monitor
        self.closing = False
        self.setWindowTitle('FishBot  ·  机器人控制台')
        self.resize(1030,730)
        self.setStyleSheet("""
        QWidget {font-family:"Noto Sans CJK SC","DejaVu Sans";font-size:14px;color:#1c344b;background:#f2f6fa;}
        QFrame#card {background:white;border:1px solid #d9e3ee;border-radius:14px;}
        QLabel {background:transparent;}
        QLabel#title {font-size:25px;font-weight:bold;color:#102942;}
        QLabel#head {font-size:16px;font-weight:bold;}
        QLabel#sub {font-size:13px;color:#59738b;}
        QPushButton,QComboBox {padding:7px 12px;border:1px solid #c7d8e6;border-radius:8px;
        font-weight:600;background:#f5f9ff;color:#195698;}
        QPushButton:hover,QComboBox:hover {background:#deebff;}
        QPushButton#primary {background:#155bc0;color:white;border:none;padding:11px 22px;}
        QPushButton#primary:hover {background:#124b98;}
        QPushButton#stop {color:#ad3e3b;background:#fff5f3;border-color:#edcfcb;}
        QPushButton:disabled {color:#94a3b8;background:#edf1f5;}
        QPlainTextEdit {background:#102236;color:#d4e5f2;border:0;border-radius:8px;padding:8px;
        font-family:"DejaVu Sans Mono","Noto Sans CJK SC";font-size:12px;}
        """)
        root=W.QVBoxLayout(self)
        root.setContentsMargins(24,18,24,20)
        root.setSpacing(14)
        bar=W.QHBoxLayout()
        root.addLayout(bar)
        def label(txt,kind='sub'):
            x=W.QLabel(txt)
            x.setObjectName(kind)
            return x
        def button(txt,action,kind=''):
            b=W.QPushButton(txt)
            b.setObjectName(kind)
            b.setCursor(C.Qt.PointingHandCursor)
            b.clicked.connect(action)
            return b
        def card():
            x=W.QFrame()
            x.setObjectName('card')
            layout=W.QVBoxLayout(x)
            layout.setContentsMargins(16,14,16,14)
            layout.setSpacing(10)
            return x,layout
        bar.addWidget(label('FishBot   机器人控制台','title'))
        bar.addStretch()
        self.all_button=button('全部启动',self.start_all,'primary')
        bar.addWidget(self.all_button)
        self.stop_button=button('全部停止',self.stop_all,'stop')
        bar.addWidget(self.stop_button)
        mid=W.QHBoxLayout()
        root.addLayout(mid,5)
        mid.setSpacing(16)
        left,l=card()
        left.setMinimumWidth(352)
        mid.addWidget(left,2)
        l.addWidget(label('设备与服务','head'))
        self.buttons,self.states={},{}
        for key,name in [('cam','相机'),('tcp','雷达'),('base','底盘控制'),('fusion','融合感知'),('tf','TF 变换')]:
            row=W.QHBoxLayout()
            col=W.QVBoxLayout()
            col.setSpacing(2)
            col.addWidget(label(name,'head'))
            self.states[key]=label('未启动')
            col.addWidget(self.states[key])
            row.addLayout(col,1)
            b=button('启动'+name,lambda checked=False,k=key:self.toggle(k))
            self.buttons[key]=b
            row.addWidget(b)
            l.addLayout(row,1)
        self.phone=None
        self.remote_button=button('手机遥控',self.show_phone)
        l.addWidget(self.remote_button)
        l.addWidget(label('TF 自动启动   ·   手机遥控需单独开启'))
        right,r=card()
        mid.addWidget(right,3)
        line=W.QHBoxLayout()
        line.addWidget(label('实时预览','head'))
        line.addStretch()
        self.select=W.QComboBox()
        self.select.addItems(['自动选择','相机画面','雷达扫描','融合测距'])
        line.addWidget(self.select)
        r.addLayout(line)
        self.view=View()
        r.addWidget(self.view,1)
        self.topic=label('等待相机或雷达接入')
        r.addWidget(self.topic)
        bottom,d=card()
        root.addWidget(bottom,2)
        row=W.QHBoxLayout()
        row.addWidget(label('运行日志','head'))
        row.addStretch()
        self.logs=W.QPlainTextEdit()
        self.logs.setReadOnly(True)
        self.logs.setMaximumBlockCount(500)
        row.addWidget(button('清空',self.logs.clear))
        d.addLayout(row)
        d.addWidget(self.logs)
        self.s.log.connect(self.write)
        self.timer=C.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(120)
        self.s.start('tf')
        self.refresh()

    def write(self,text):
        self.logs.appendPlainText(time.strftime('%H:%M:%S')+'  '+text)

    def show_phone(self):
        if self.phone is None:
            from phone_remote import Phone
            self.phone=Phone(self)
            self.phone.setAttribute(C.Qt.WA_DeleteOnClose)
            self.phone.finished.connect(self.clear_phone)
        self.phone.show()
        self.phone.raise_()
        self.phone.activateWindow()

    def clear_phone(self):
        self.phone=None

    def stop_phone(self):
        if self.phone is not None:
            self.phone.close()

    def stop_all(self):
        self.stop_phone()
        self.s.shutdown()

    def start_all(self):
        self.s.all()
        self.refresh()

    def toggle(self,k):
        if k=="base" and self.s.active(k):
            self.stop_phone()
        if self.s.active(k):
            self.s.stop_group(k)
        elif k=='fusion':
            self.s.start('fusion')
        else:
            self.s.start(k)
        self.refresh()

    def refresh(self):
        s,m=self.s,self.m
        s.poll()
        stopping=any(j.deadline for j in s.jobs.values())
        if self.closing:
            if not s.jobs and not s.stopper:
                self.close()
            return
        self.stop_button.setEnabled(bool(s.jobs))
        self.all_button.setEnabled(not stopping and not all(s.active(k) for k in NAMES))
        for k,b in self.buttons.items():
            group=['tcp','lidar','yaw'] if k=='tcp' else [k]
            busy=any(n in s.jobs and not s.active(n) for n in group)
            running=s.active(k)
            b.setEnabled(not busy and not (k=='fusion' and s.want_fusion))
            b.setText(('停止' if running else '启动')+{'base':'底盘控制','tcp':'雷达','tf':' TF','fusion':'融合感知'}.get(k,NAMES[k]))
            color='#667b90'
            msg='未启动'
            if busy:
                msg='正在停止'
            elif running:
                ready=m.recent(k)
                msg='已收到数据' if ready else '等待数据'
                if k=='tcp':
                    ready=s.connected and m.recent('lidar') and m.recent('yaw')
                    msg='扫描与校正正常' if ready else ('等待扫描' if s.connected else '等待 TCP 连接')
                if k=='base':
                    msg='里程计在线' if ready else '等待 /odom'
                if k=='tf':
                    msg='静态 TF 就绪' if ready else '等待静态 TF'
                    if ready and m.recent('odom_tf'):
                        msg='静态与动态 TF 在线'
                color='#087e63' if ready else '#a3610c'
            elif any(n in s.errors for n in group):
                msg,color='启动异常，请查看日志','#bc4344'
            elif k=='fusion' and s.want_fusion:
                msg='等待雷达与相机启动'
            self.states[k].setText('●  '+msg)
            self.states[k].setStyleSheet('color:'+color)
        selected=self.select.currentIndex()
        choices=[['fusion','cam','yaw','lidar'],['cam'],['yaw','lidar'],['fusion']][selected]
        key=next((k for k in choices if m.recent(k) and k in m.frames),None)
        self.view.image=m.frames.get(key) if key in ('cam','fusion') else None
        self.view.scan=m.frames.get(key) if key in ('lidar','yaw') else None
        self.topic.setText({'cam':'/fishbot_camera_raw   ·   转正预览','fusion':'/fusion/association_image   ·   V7',
                            'lidar':'/scan','yaw':'/scan_corrected'}.get(key,'等待相机或雷达接入'))
        self.view.update()

    def closeEvent(self,event):
        self.stop_phone()
        if not self.s.jobs and not self.s.stopper:
            event.accept()
            return
        event.ignore()
        if not self.closing:
            self.closing=True
            self.setEnabled(False)
            self.write('正在关闭本窗口启动的服务…')
            self.s.shutdown()


def main():
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    app=W.QApplication(sys.argv)
    lock=C.QLockFile(str(Path(tempfile.gettempdir())/f'fishbot-panel-{os.getuid()}.lock'))
    if not lock.tryLock(0):
        W.QMessageBox.information(None,'FishBot','控制台已打开，请检查已有窗口。')
        return
    rclpy.init(args=[])
    monitor=Monitor()
    executor=SingleThreadedExecutor()
    executor.add_node(monitor.node)
    panel=Panel(Supervisor(),monitor)
    def spin():
        for _ in range(4):
            executor.spin_once(timeout_sec=0)
    timer=C.QTimer(panel)
    timer.timeout.connect(spin)
    timer.start(20)
    for sig in (signal.SIGINT,signal.SIGTERM):
        signal.signal(sig,lambda *_:panel.close())
    panel.show()
    app.exec_()
    timer.stop()
    executor.shutdown()
    monitor.node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    lock.unlock()


if __name__=='__main__':
    main()
