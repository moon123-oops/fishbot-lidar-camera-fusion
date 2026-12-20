import http.client
import json
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

os.environ['QT_QPA_PLATFORM']='offscreen'
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import panel
from phone_remote import Server, Drive, qr

def run():
    app=panel.W.QApplication([])
    commands=[]
    online=[True]
    drive=Drive(lambda v,w:commands.append((v,w)),lambda:online[0])
    server=Server('127.0.0.1',drive,0)
    def req(seq,action='state',client='phone0001',token=server.token,**kw):
        c=http.client.HTTPConnection(*server.server_address,timeout=2)
        headers={'Origin':'http://'+server.host, 'X-FishBot':token}
        c.request('POST','/control',json.dumps(dict(action=action,seq=seq,client=client,**kw)),headers)
        resp=c.getresponse()
        return resp.status,json.loads(resp.read())
    try:
        assert not qr('http://'+server.host+'/#'+server.token).isNull()
        c=http.client.HTTPConnection(*server.server_address,timeout=2)
        c.request('GET','/')
        page=c.getresponse().read()
        assert server.token.encode() not in page and b'pointercancel' in page
        assert req(0,token='bad')[0]==403
        code,state=req(1)
        assert code==200 and not commands
        def send(seq,v,w):
            return req(seq,'drive',v=v,w=w,stamp=state['stamp'],epoch=state['epoch'])[0]
        assert send(2,.08,0)==200 and commands[-1]==(.08,0)
        assert req(3,client='phone0002')[0]==409
        assert req(4,'stop')[0]==200 and commands[-1]==(0,0)
        assert send(3,.08,0)==409
        assert send(5,.08,0)==412
        _,state=req(6)
        assert send(7,0,-.5)==200 and commands[-1]==(0,-.5)
        time.sleep(.44)
        assert commands[-1]==(0,0) and not drive.active
        _,state=req(8)
        assert send(9,.3,0)==412
        _,state=req(10)
        assert send(11,0,-1.1)==412
        _,state=req(12)
        assert send(13,-.08,0)==200
        online[0]=False
        time.sleep(.08)
        assert commands[-1]==(0,0)
        _,state=req(14)
        assert send(15,.05,0)==412
        online[0]=True
        _,state=req(16)
        assert send(17,0,.4)==200
    finally:
        server.stop()
    assert commands[-1]==(0,0)
    with patch.object(panel.Supervisor,'start'):
        w=panel.Panel(panel.Supervisor(),SimpleNamespace(frames={},recent=lambda _:False))
        w.show()
        app.processEvents()
        w.remote_button.click()
        app.processEvents()
        assert w.phone.isVisible()
        w.stop_all()
        app.processEvents()
        assert w.phone is None
        w.close()
    print('HTTP, pairing, limits, stop, timeout, replay, odometry loss and panel close OK')

if __name__=='__main__':
    run()
