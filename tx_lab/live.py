"""Live bearing control. Only the worker owns the IIO context."""
import queue
import multiprocessing as mp

TIMEOUT=8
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
        root.title("方位联调  |  LibreSDR TX1 · v1.2")
        self.ctx = mp.get_context("spawn")
        self.active = self.closing = False
        self.job = None
        self.uri = tk.StringVar()
        self.snapshot=None
        self.actual=tk.StringVar(value='先在 IIO 配置，再点只读检查。工具仅送 TX1 IQ。')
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
        ttk.Label(body,textvariable=self.actual,wraplength=515).pack(anchor='w')
        ttk.Label(body,text='仅屏蔽箱内同轴衰减连接，拆除天线 · DMA 5 MSPS · TX1',foreground='#934608').pack(anchor='w')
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
        self.halt.configure(text='取消检查' if mode=='probe' else '停止发送 / 预览',
                            state='normal' if on else 'disabled')
        for w in self.edits:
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
        if mode=='probe':
            self.snapshot=None
            self.actual.set('等待读取…')
        if mode=='send' and (self.snapshot is None or self.checked_uri!=uri):
            return messagebox.showinfo('检查参数','先点只读检查，确认发送板参数。')
        if mode=='send' and not messagebox.askyesno('确认封闭台架',
            f'{bench.describe(self.snapshot)}\n确认 {uri} 是发送板，已拆除天线、接好同轴衰减器并在屏蔽箱内？\n请确认衰减安全。工具不改衰减，停止推流不等于关闭射频。',default='no'):
            return
        self.commands=self.ctx.Queue()
        self.commands.cancel_join_thread()
        self.events=self.ctx.Queue()
        self.stop=self.ctx.Event()
        self.cancelled=False
        self.deadline=time.monotonic()+TIMEOUT
        self.stage='启动任务'
        self.busy(True,mode)
        self.angle.set('— °')
        self.status.set({'probe':'正在读取…','preview':'离线预览 · 不连接板卡','send':'正在复核发送板…'}[mode])
        self.mode=mode
        self.job=self.ctx.Process(target=worker,daemon=True,
            args=(mode,uri,motion,self.commands,self.events,self.stop,self.snapshot))
        try:
            self.job.start()
        except Exception as exc:
            self.finish(str(exc),True)

    def finish(self,text,error=False):
        if self.job.pid is not None:
            self.job.join(.15)
            if self.job.is_alive():
                self.job.terminate()
                self.job.join(.25)
            if not self.job.is_alive():
                self.job.close()
        self.job=None
        self.commands.close()
        self.events.close()
        self.busy(False)
        if self.mode=='probe':
            if error or isinstance(text,str):
                self.actual.set('当前参数未确认')
            else:
                self.snapshot=text
                self.checked_uri=self.uri.get().strip()
                self.actual.set(bench.describe(text))
                text='读取成功 · '+bench.describe(text)
        self.status.set(text)
        self.details.set('任务结束')
        if error and self.mode=='send':
            messagebox.showwarning('请检查发送板',text+'。无法确认射频状态，请关闭发送板电源。')
        if self.closing:
            self.root.destroy()

    def poll(self):
        try:
            while True:
                kind,data=self.events.get_nowait()
                if kind in ('done','error'):
                    self.finish(data,kind=='error')
                    return
                if self.cancelled:
                    continue
                if kind=='stage':
                    self.stage=data
                    self.status.set(data)
                    continue
                if kind=='update':
                    self.deadline=time.monotonic()+TIMEOUT
                    a,b,moving=data
                    self.angle.set(f'{a:.3f}°')
                    self.details.set(('转动中' if moving else '保持中')+f'  ·  目标 {b:.3f}°')
                    if self.mode=='send':
                        self.stage='发送数据'
                        self.status.set('正在发送 · 显示值为已提交的设定方位，实测请看接收板 COM23')
        except queue.Empty:
            pass
        except (EOFError,OSError):
            self.finish('工作进程通信中断',True)
            return
        if not self.job.is_alive():
            self.finish(f'工作进程异常退出 {self.job.exitcode}，请检查 Python 和 libiio 位数',True)
        elif time.monotonic()>=self.deadline:
            self.finish(f'{self.stage}超时。请核对发送板 URI、网卡和 IIO 服务。',True)

    def tick(self):
        if self.active:
            self.poll()
        if self.active or not self.closing:
            self.root.after(50,self.tick)

    def cancel(self):
        if not self.active or self.cancelled:
            return
        self.cancelled=True
        if self.mode=='probe':
            self.job.terminate()
            self.finish('已取消只读检查，未写入板卡')
            return
        self.stop.set()
        self.deadline=time.monotonic()+4
        self.stage='停止'
        self.status.set('正在停止，最多等待 4 秒…')

    def close(self):
        if self.active:
            self.closing=True
            self.cancel()
        else:
            self.root.destroy()


def worker(mode,uri,motion,commands,events,stop,snapshot):
    def stage(text):
        events.put(('stage',text))
    try:
        if mode!='preview':
            stage('加载 libiio')
            lib=bench.library()
            stage('连接 '+uri)
        data=frames(motion,commands,events,stop)
        if mode=='probe':
            result=bench.stream(lib,uri,stage=stage)
        elif mode=='preview':
            deadline=time.monotonic()
            for _ in data:
                deadline+=DT
                stop.wait(max(0,deadline-time.monotonic()))
            result='预览已停止'
        else:
            bench.stream(lib,uri,data,stage,stop,snapshot)
            result='推流已停止，未修改射频参数，请在 IIO 确认发射状态'
        events.put(('done',result))
    except Exception as exc:
        events.put(('error',str(exc)))

if __name__=='__main__':
    mp.freeze_support()
    root=tk.Tk()
    App(root)
    root.mainloop()
