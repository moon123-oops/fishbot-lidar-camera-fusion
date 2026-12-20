import os
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
os.environ['QT_QPA_PLATFORM']='offscreen'
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import panel as ui
from PyQt5.QtTest import QTest

class Fake:
    commands=[]
    def __init__(self,args,tty,emit):
        self.commands.append(args)
        self.deadline=None
        self.code=None
        self.p=SimpleNamespace(pid=len(self.commands),poll=lambda:self.code)
    def send(self,sig):
        self.code=0

def run():
    app=ui.W.QApplication([])
    with tempfile.TemporaryDirectory() as tmp, patch.object(ui,'Process',Fake),patch.object(ui,'SERIAL',Path(tmp)/'tty'):
        m=SimpleNamespace(frames={},recent=lambda _:False)
        s=ui.Supervisor()
        w=ui.Panel(s,m)
        w.show()
        QTest.qWait(100)
        assert list(s.jobs)==['tf']
        w.grab().save('/tmp/fishbot-panel.png')
        w.buttons['cam'].click()
        assert s.active('cam')
        assert not w.findChildren(ui.W.QCheckBox)
        w.all_button.click()
        assert set(s.jobs)=={'cam','base','tf','tcp'}
        assert Fake.commands[2][0]=='docker' and Fake.commands[2][-2]=='8888'
        ui.SERIAL.touch()
        s.line('tcp',s.jobs['tcp'].p.pid,'来自客户端的连接已建立')
        assert s.active('yaw') and s.active('lidar') and s.active('fusion')
        assert Fake.commands[-1][-1]=='stationary:=false'
        s.all()
        assert len(Fake.commands)==7
        w.buttons['tcp'].click()
        QTest.qWait(200)
        assert set(s.jobs)=={'cam','base','tf'}
        w.stop_button.click()
        QTest.qWait(200)
        assert not s.jobs
        w.buttons['tcp'].click()
        assert not s.jobs and ui.SERIAL.is_file()
        ui.SERIAL.unlink()
        ui.SERIAL.symlink_to('/dev/pts/9999999')
        w.buttons['tcp'].click()
        assert s.active('tcp')
        w.close()
        QTest.qWait(400)
        assert not w.isVisible() and not s.jobs
        print('GUI checks passed')

if __name__=='__main__':
    run()
