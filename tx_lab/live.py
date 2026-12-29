"""Live bearing control. Only the worker owns the IIO context."""
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox
import numpy as np
import bench
from signal_gen import Motion, DT, make_block


def frames(motion, commands, events, stop):
    rng = np.random.default_rng()
    k = step = 0
    while not stop.is_set():
        try:
            while True:
                cmd, values = commands.get_nowait()
                here = motion.at(step*DT)
                if cmd == 'hold':
                    motion = Motion(here, here, 1, '最短')
                else:
                    a,b,t,route = values
                    motion = Motion(here if cmd=='retarget' else a,b,t,route)
                step = 0
        except queue.Empty:
            pass
        yield make_block(k,rng,motion,step*DT)
        k += 1
        step += 1
        moving = step*DT < motion.seconds and motion.delta != 0
        events.put(('update',(motion.at(step*DT),motion.stop,moving)))


class App:
    def __init__(self, root):
        self.root = root
        root.title("方位联调  |  LibreSDR TX1")
        self.events = queue.Queue()
        self.active = self.closing = False
        self.stop = threading.Event()
        self.uri = tk.StringVar()
        self.route = tk.StringVar(value='最短')
        self.fields = [tk.StringVar(value=x) for x in ('115','150','6')]
        self.status = tk.StringVar(value='待机 · 尚未连接设备')
        self.angle = tk.StringVar(value='— °')
        self.details = tk.StringVar(value='到达终点后保持角度，持续输出，直到手动停止')
        body=ttk.Frame(root,padding=20)
        body.pack(fill='both',expand=True)
        def row():
            f=ttk.Frame(body)
            f.pack(fill='x',pady=6)
            return f
        def button(f,text,fn):
            b=ttk.Button(f,text=text,command=fn)
            b.pack(side='left',padx=4)
            return b
        ttk.Label(body,text='发送端设定方位  /  飞机指向地面台').pack(anchor='w')
        ttk.Label(body,textvariable=self.angle,font=('Arial',36,'bold'),foreground='#006b69').pack(anchor='w')
        ttk.Label(body,textvariable=self.details).pack(anchor='w')
        f=row()
        for text,v in zip(('起点 °','终点 °','变化秒数'),self.fields):
            ttk.Label(f,text=text).pack(side='left')
            ttk.Entry(f,width=8,textvariable=v).pack(side='left',padx=6)
        self.direction=ttk.Combobox(f,width=8,textvariable=self.route,state='readonly',values=('最短','顺时针','逆时针'))
        self.direction.pack(side='left')
        f=row()
        self.edits=[button(f,'按起点重新走',lambda:self.change('restart')),
                    button(f,'从当前转向新终点',lambda:self.change('retarget')),
                    button(f,'保持当前角度',lambda:self.change('hold'))]
        ttk.Separator(body).pack(fill='x',pady=8)
        f=row()
        ttk.Label(f,text='发射板 URI').pack(side='left')
        self.entry=ttk.Entry(f,textvariable=self.uri,width=28)
        self.entry.pack(side='left',padx=6)
        self.probe=button(f,'只读检查',lambda:self.start('probe'))
        ttk.Label(body,text='仅屏蔽箱内同轴衰减连接，拆除天线 · 1000 MHz LO · 5 MSPS · TX1',foreground='#934608').pack(anchor='w')
        f=row()
        self.preview=button(f,'离线预览',lambda:self.start('preview'))
        self.send=button(f,'开始发送…',lambda:self.start('send'))
        self.halt=button(f,'停止发送 / 预览',self.cancel)
        ttk.Label(body,textvariable=self.status,wraplength=540).pack(anchor='w',pady=6)
        self.busy(False)
        root.protocol('WM_DELETE_WINDOW',self.close)
        root.after(50,self.tick)

    def busy(self,on,mode=None):
        self.active=on
        for w in [self.preview,self.send,self.entry,self.probe]:
            w.configure(state='disabled' if on else 'normal')
        for w in self.edits+[self.halt]:
            w.configure(state='normal' if on and mode!='probe' else 'disabled')

    def values(self):
        v=tuple(float(s.get()) for s in self.fields)+(self.route.get(),)
        Motion(*v)
        return v

    def change(self,cmd):
        try:
            self.commands.put((cmd,None if cmd=='hold' else self.values()))
        except ValueError as e:
            messagebox.showerror('检查输入',str(e))

    def start(self,mode):
        uri=self.uri.get().strip()
        try:
            if mode!='preview' and (not uri.startswith(('ip:','usb:')) or not uri.split(':',1)[1]):
                raise ValueError('填写发送板的 URI，例如 ip:192.168.1.10')
            motion=None if mode=='probe' else Motion(*self.values())
        except ValueError as e:
            return messagebox.showerror('检查输入',str(e))
        if mode=='send' and not messagebox.askyesno('确认封闭台架',
            f'确认 {uri} 是发送板，已拆除天线、接好同轴衰减器并在屏蔽箱内？\n将持续发送至手动停止。',default='no'):
            return
        self.commands=queue.Queue()
        self.stop.clear()
        self.busy(True,mode)
        self.angle.set('— °')
        self.status.set({'probe':'正在读取…','preview':'离线预览 · 不连接板卡','send':'正在配置发送板…'}[mode])
        self.mode=mode
        threading.Thread(target=self.worker,args=(mode,uri,motion)).start()

    def worker(self,mode,uri,motion):
        try:
            data=frames(motion,self.commands,self.events,self.stop)
            if mode=='probe':
                a,b,d=bench.stream(bench.library(),uri)
                result=f'读取成功 · TX LO {a/1e6:g} MHz · PHY {b/1e6:g} MSPS · DMA {d/1e6:g} MSPS'
            elif mode=='preview':
                deadline=time.monotonic()
                for _ in data:
                    deadline+=DT
                    self.stop.wait(max(0,deadline-time.monotonic()))
                result='预览已停止'
            else:
                bench.stream(bench.library(),uri,data)
                result='已结束推流，发送衰减已调至最大'
            self.events.put(('done',result))
        except Exception as exc:
            self.events.put(('error',str(exc)))

    def tick(self):
        try:
            while True:
                kind,data=self.events.get_nowait()
                if kind=='update':
                    a,b,moving=data
                    self.angle.set(f'{a:.3f}°')
                    self.details.set(('转动中' if moving else '保持中')+f'  ·  目标 {b:.3f}°')
                    if self.mode=='send' and not self.stop.is_set():
                        self.status.set('正在发送 · 显示值为已提交的设定方位，实测请看接收板 COM23')
                else:
                    self.busy(False)
                    self.status.set(data)
                    if kind=='error':
                        messagebox.showerror('操作失败',data)
                    if self.closing:
                        self.root.destroy()
                        return
        except queue.Empty:
            pass
        self.root.after(50,self.tick)

    def cancel(self):
        self.stop.set()
        self.status.set('正在停止，请等待…')

    def close(self):
        if self.active:
            self.closing=True
            self.cancel()
        else:
            self.root.destroy()


if __name__=='__main__':
    root=tk.Tk()
    App(root)
    root.mainloop()
