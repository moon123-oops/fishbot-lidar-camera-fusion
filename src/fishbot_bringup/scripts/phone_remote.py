"""Opt-in LAN remote. The watchdog is independent of Qt's event loop."""
import ipaddress
import json
import math
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import secrets
import threading
import time

from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W
from PyQt5.QtNetwork import QNetworkInterface
from geometry_msgs.msg import Twist

PORT = 8765
TIMEOUT = .35
MAX_LINEAR = .25
MAX_TURN = 1.0


class Drive:
    def __init__(self, publish, ready, clock=time.monotonic):
        self.publish, self.ready, self.clock = publish, ready, clock
        self.lock = threading.Lock()
        self.owner = None
        self.last = -1
        self.closed = False
        self.active = False
        self.deadline = self.zero_until = self.owner_until = 0.
        self.epoch = secrets.token_hex(12)

    def halt(self):
        if self.active:
            self.zero_until = self.clock() + .25
            self.active = False
            self.publish(0., 0.)
        self.epoch = secrets.token_hex(12)

    def tick(self):
        with self.lock:
            now = self.clock()
            if self.closed:
                return
            if self.active and (now >= self.deadline or not self.ready()):
                self.halt()
            elif not self.active and now < self.zero_until:
                self.publish(0., 0.)

    def close(self):
        with self.lock:
            self.closed = True
            self.halt()
            if self.clock() < self.zero_until:
                self.publish(0., 0.)

    def handle(self, data):
        with self.lock:
            now = self.clock()
            if self.closed:
                return 410, {}
            client, seq = data.get('client'), data.get('seq')
            if not isinstance(client, str) or not 8 <= len(client) <= 64 or type(seq)!=int or seq<0:
                return 400, {}
            if self.owner != client:
                if now < self.owner_until or self.active:
                    return 409, {}
                self.owner, self.last = client, -1
                self.halt()
            if seq <= self.last:
                return 409, {}
            self.last, self.owner_until = seq, now+2
            mode = data.get('action')
            ready = self.ready()
            if self.active and (now >= self.deadline or not ready):
                self.halt()
            if mode == 'stop':
                self.halt()
            elif mode == 'drive':
                v, w, sent = (data.get(k) for k in ('v','w','stamp'))
                if not all(type(x) in (int,float) and abs(x)<1e12 and math.isfinite(x)
                           for x in (v,w,sent)):
                    self.halt()
                    return 400, {}
                # Client echoes the last server timestamp. No wall-clock sync required.
                if (not ready or data.get('epoch') != self.epoch or not 0 <= now-sent < .30
                        or abs(v)>MAX_LINEAR or abs(w)>MAX_TURN):
                    self.halt()
                    return 412, {}
                self.active = True
                self.deadline = now + TIMEOUT
                self.publish(float(v), float(w))
            elif mode != 'state':
                self.halt()
                return 400, {}
            return 200, dict(ready=ready,stamp=now,epoch=self.epoch)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, code, body, mime='application/json'):
        self.send_response(code)
        self.send_header('Content-Type',mime+'; charset=utf-8')
        self.send_header('Content-Length',str(len(body)))
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Frame-Options','DENY')
        self.send_header('Referrer-Policy','no-referrer')
        self.send_header('Content-Security-Policy',
                         "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; frame-ancestors 'none'")
        self.end_headers()
        try:
            self.wfile.write(body)
        except OSError:
            pass

    def do_GET(self):
        if self.path != '/' or self.headers.get('Host') != self.server.host:
            return self.reply(404,b'{}')
        self.reply(200,self.server.page,'text/html')

    def do_POST(self):
        host = self.server.host
        key = self.headers.get('X-FishBot','')
        if (self.path!='/control' or self.headers.get('Host')!=host
                or self.headers.get('Origin')!='http://'+host
                or not key.isascii() or not secrets.compare_digest(key,self.server.token)):
            return self.reply(403,b'{}')
        try:
            n=int(self.headers.get('Content-Length','0'))
            if not 0<n<=1024:
                raise ValueError
            data=json.loads(self.rfile.read(n))
            if not isinstance(data,dict):
                raise ValueError
        except (ValueError, OSError, RecursionError):
            return self.reply(400,b'{}')
        code,resp=self.server.drive.handle(data)
        self.reply(code,json.dumps(resp).encode())


class Server(ThreadingHTTPServer):
    daemon_threads=True

    def __init__(self, ip, drive, port=PORT):
        self.drive=drive
        self.page=Path(__file__).with_name('remote.html').read_bytes()
        self.token=secrets.token_urlsafe(24)
        super().__init__((ip,port),Handler)
        self.host='%s:%s'%self.server_address
        self.done=threading.Event()
        threading.Thread(target=self.watchdog,daemon=True).start()
        threading.Thread(target=self.serve_forever,args=(.05,),daemon=True).start()

    def get_request(self):
        sock,addr=super().get_request()
        sock.settimeout(1)
        return sock,addr

    def watchdog(self):
        while not self.done.wait(.025):
            self.drive.tick()

    def stop(self):
        self.drive.close()
        self.done.set()
        self.shutdown()
        self.server_close()


def qr(url):
    from reportlab.graphics.barcode.qrencoder import QRCode
    code=QRCode(5,0)
    code.addData(url)
    code.make()
    n=code.getModuleCount()
    image=G.QPixmap((n+8)*5,(n+8)*5)
    image.fill(C.Qt.white)
    painter=G.QPainter(image)
    for y in range(n):
        for x in range(n):
            if code.isDark(y,x):
                painter.fillRect((x+4)*5,(y+4)*5,5,5,C.Qt.black)
    painter.end()
    return image


class Phone(W.QDialog):
    def __init__(self, panel):
        super().__init__(panel)
        self.panel=panel
        self.server=self.pub=None
        self.setWindowTitle('FishBot · 手机遥控')
        self.setMinimumWidth(410)
        layout=W.QVBoxLayout(self)
        layout.setSpacing(12)
        layout.setContentsMargins(22,20,22,20)
        layout.addWidget(W.QLabel('选择与 iPhone 同一局域网的网卡'))
        self.ips=W.QComboBox()
        for net in QNetworkInterface.allInterfaces():
            if not net.flags() & QNetworkInterface.IsUp:
                continue
            for entry in net.addressEntries():
                addr=entry.ip().toString()
                if ':' in addr:
                    continue
                if any(ipaddress.ip_address(addr) in ipaddress.ip_network(sub)
                       for sub in ('10.0.0.0/8','172.16.0.0/12','192.168.0.0/16')):
                    self.ips.addItem(net.name()+'   '+addr,addr)
                    if net.name().startswith('wl'):
                        self.ips.setCurrentIndex(self.ips.count()-1)
        layout.addWidget(self.ips)
        self.code=W.QLabel('仅在可信 Wi-Fi 下开启，连接使用局域网 HTTP。')
        self.code.setAlignment(C.Qt.AlignCenter)
        layout.addWidget(self.code)
        self.link=W.QLabel()
        self.link.setTextInteractionFlags(C.Qt.TextSelectableByMouse)
        self.link.setWordWrap(True)
        layout.addWidget(self.link)
        self.state=W.QLabel('开启后用 iPhone 相机扫码，在 Safari 中打开。')
        layout.addWidget(self.state)
        self.toggle=W.QPushButton('开启手机遥控')
        self.toggle.setEnabled(self.ips.count()>0)
        if not self.ips.count():
            self.state.setText('未找到局域网 IPv4 地址，请连接 Wi-Fi 后重新打开。')
        self.toggle.clicked.connect(self.switch)
        layout.addWidget(self.toggle)
        layout.addWidget(W.QLabel('关闭此窗口即停用遥控。请勿同时使用键盘遥控。'))
        self.timer=C.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(250)

    def ready(self):
        return (self.pub is not None and self.panel.s.active('base')
                and clock_age(self.panel.m.time.get('base')) < .7
                and self.pub.get_subscription_count()>0)

    def publish(self,v,w):
        msg=Twist()
        msg.linear.x=v
        msg.angular.z=w
        self.pub.publish(msg)

    def refresh(self):
        if self.server:
            if not self.panel.s.active('base'):
                self.stop()
                return
            mode='手机已配对' if self.server.drive.owner_until>time.monotonic() else '等待扫码'
            self.state.setText(mode+'   ·   '+('底盘就绪' if self.ready() else '等待 /odom 和 /cmd_vel 订阅'))

    def switch(self):
        if self.server:
            self.stop()
            return
        if not self.panel.s.active('base'):
            self.state.setText('请先在控制台启动底盘控制。')
            return
        try:
            self.pub=self.panel.m.node.create_publisher(Twist,'/cmd_vel',1)
            self.server=Server(self.ips.currentData(),Drive(self.publish,self.ready))
        except Exception as err:
            self.stop()
            self.state.setText('启动失败：'+str(err))
            return
        self.panel.remote_button.setText('遥控已开启')
        self.ips.setEnabled(False)
        url='http://'+self.server.host+'/#'+self.server.token
        try:
            self.code.setPixmap(qr(url))
        except Exception:
            self.code.setText('请在 Safari 输入下方完整地址')
        self.link.setText(url)
        self.toggle.setText('停车并关闭遥控')
        self.refresh()

    def stop(self):
        if self.server:
            self.server.stop()
            self.server=None
        if self.pub is not None:
            self.panel.m.node.destroy_publisher(self.pub)
            self.pub=None
        self.panel.remote_button.setText('手机遥控')
        self.ips.setEnabled(self.ips.count()>0)
        self.toggle.setText('开启手机遥控')
        self.code.setText('局域网服务已关闭')
        self.link.clear()
        self.state.setText('重新开启会生成新的配对码。')

    def done(self, result):
        self.stop()
        super().done(result)


def clock_age(t):
    return time.monotonic()-t if t is not None else float('inf')
