"""Windows UI lifecycle regression. Optional argument is a read-only board URI."""
import sys
import time
from unittest.mock import patch
import live


def blocked(*args):
    time.sleep(60)


def wait(root, condition, limit):
    end=time.monotonic()+limit
    while not condition():
        assert time.monotonic()<end, "UI timeout"
        root.update()
        time.sleep(.01)


if __name__=='__main__':
    root=live.tk.Tk()
    root.withdraw()
    app=live.App(root)
    app.uri.set('ip:dummy')
    with patch.object(live,'worker',blocked):
        app.probe.invoke()
        assert app.halt.instate(['!disabled'])
        app.halt.invoke()
        assert not app.active and '取消' in app.status.get()
        print('cancel OK')
        app.probe.invoke()
        wait(root,lambda:not app.active,10)
        assert '超时' in app.status.get()
        print('timeout OK')
    app.preview.invoke()
    wait(root,lambda:app.angle.get()!='— °',5)
    app.halt.invoke()
    wait(root,lambda:not app.active,5)
    assert '预览已停止' in app.status.get()
    print('preview retry OK')
    if len(sys.argv)>1:
        app.uri.set(sys.argv[1])
        app.probe.invoke()
        wait(root,lambda:not app.active,10)
        print(app.status.get())
        assert '读取成功' in app.status.get()
    with patch.object(live,'worker',blocked):
        app.probe.invoke()
        app.close()
        assert not app.active
        print('close OK')
