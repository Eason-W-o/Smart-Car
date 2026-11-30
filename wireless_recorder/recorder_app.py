"""Local desktop receiver. Does not send motor/parameter commands."""
import json
import os
from pathlib import Path
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox
import serial
import serial.tools.list_ports
from recorder_core import Recorder, recover_interrupted, ELEMENTS

BASE=Path(sys.executable).parent if getattr(sys,'frozen',False) else Path(__file__).resolve().parent
PROJECT=BASE.parent.parent

class App:
    def __init__(self,root):
        self.root=root;root.title('智能车自动跑车记录器 V3（环岛状态）');root.geometry('900x650')
        self.messages=queue.Queue();self.stop=threading.Event();self.thread=None;self.receiver=None
        self.root_dir=PROJECT/'跑车记录';self.root_dir.mkdir(exist_ok=True)
        recovered=recover_interrupted(self.root_dir)
        for path in recovered:self.messages.put('恢复上次意外中断的记录（不完整）：'+str(path))
        self.last_done=0
        self.port=tk.StringVar(value='COM11');self.baud=tk.StringVar(value='460800')
        self.state=tk.StringVar(value='尚未连接：先烧录配套的 run_recorder 固件，再连接。')
        self.detail=tk.StringVar(value='等待合法遥测；“串口打开”不代表收到有效数据。')
        box=ttk.Frame(root,padding=20);box.pack(fill='both',expand=True)
        ttk.Label(box,text='智能车 · 自动跑车记录',font=('Microsoft YaHei',22,'bold')).pack(anchor='w')
        ttk.Label(box,text='按车上 C15 启动后自动建档；按 C14 停车 / 终点 / 故障后自动保存 ZIP。').pack(anchor='w',pady=10)
        row=ttk.Frame(box);row.pack(fill='x',pady=10)
        ttk.Label(row,text='串口').pack(side='left');self.ports=ttk.Combobox(row,textvariable=self.port,width=16)
        self.ports.pack(side='left',padx=8)
        ttk.Button(row,text='刷新',command=self.refresh).pack(side='left')
        ttk.Label(row,text='波特率').pack(side='left',padx=(20,8))
        ttk.Combobox(row,textvariable=self.baud,values=['460800'],width=10,state='readonly').pack(side='left')
        self.connect_btn=ttk.Button(row,text='连接并等待跑车',command=self.connect);self.connect_btn.pack(side='left',padx=12)
        ttk.Button(row,text='断开',command=self.disconnect).pack(side='left')
        ttk.Label(box,textvariable=self.state,font=('Microsoft YaHei',12,'bold'),wraplength=840).pack(anchor='w',pady=8)
        ttk.Label(box,textvariable=self.detail,wraplength=840).pack(anchor='w',pady=4)
        ttk.Label(box,text='保存位置：'+str(self.root_dir),wraplength=840).pack(anchor='w',pady=8)
        row=ttk.Frame(box);row.pack(fill='x',pady=8)
        ttk.Button(row,text='打开记录文件夹',command=lambda:os.startfile(self.root_dir)).pack(side='left')
        ttk.Button(row,text='打开最新报告',command=self.report).pack(side='left',padx=10)
        self.log=tk.Text(box,height=12,wrap='word',font=('Microsoft YaHei',10));self.log.pack(fill='both',expand=True)
        ttk.Label(box,text='停止记录后保留连接约 2 秒。直接断电/掉线会标记“不完整”。逐飞助手与本程序不能同时占用串口。',wraplength=840).pack(anchor='w',pady=10)
        self.refresh();root.after(100,self.update);root.protocol('WM_DELETE_WINDOW',self.close)

    def refresh(self):
        ports=list(serial.tools.list_ports.comports())
        self.ports['values']=[p.device for p in ports]
        if ports and self.port.get() not in self.ports['values']:
            p=next((p for p in ports if p.vid==0x2e3c),ports[0]);self.port.set(p.device)

    def connect(self):
        if self.thread and self.thread.is_alive():return
        self.stop.clear();self.connect_btn['state']='disabled'
        self.receiver=Recorder(self.root_dir,BASE/'firmware_profiles',self.messages.put)
        self.last_done=0
        self.thread=threading.Thread(target=self.read,args=(self.port.get(),int(self.baud.get())),daemon=True)
        self.thread.start()

    def read(self,port,baud):
        try:
            with serial.Serial(port,baud,timeout=.1) as link:
                self.messages.put('串口已打开；等待配套固件的合法遥测…')
                while not self.stop.is_set():
                    data=link.read(min(8192,max(1,link.in_waiting)))
                    self.receiver.feed(data)
        except Exception as e:
            self.messages.put('连接错误：'+str(e))
        finally:
            try:self.receiver.close('receiver_disconnected',True)
            except Exception as e:self.messages.put('归档失败，请保留“进行中”文件夹：'+str(e))
            self.messages.put('__DISCONNECTED__')

    def disconnect(self):
        self.stop.set()

    def update(self):
        try:
            while True:
                msg=self.messages.get_nowait()
                if msg=='__DISCONNECTED__':self.connect_btn['state']='normal';continue
                self.state.set(msg);self.log.insert('end',time.strftime('%H:%M:%S')+' '+msg+'\n');self.log.see('end')
        except queue.Empty:pass
        r=self.receiver
        if r:
            age=(time.monotonic()-r.last_rx) if r.last_rx else None
            status=('串口无字节：检查车端发送/模块状态' if not r.total_rx else '有字节但无合法遥测：核对固件/波特率') if age is None else f'距最近遥测 {age:.1f} 秒'
            sample=r.last_sample
            element=ELEMENTS[sample['element']] if sample and sample['element']<len(ELEMENTS) else '未知'
            route=f' | 当前识别：{element}' if sample else ''
            self.detail.set(f'{status}{route} | 收字节 {r.total_rx} | 合法包 {r.parser.stats["packets"]} | CRC错误 {r.parser.stats["crc_errors"]} | 丢包 {r.parser.stats["packet_gaps"]} | 已归档 {len(r.done)} 次')
        self.root.after(200,self.update)

    def report(self):
        paths=sorted(self.root_dir.glob('第*次_*/report.html'),key=lambda p:p.stat().st_mtime)
        if paths:os.startfile(paths[-1])
        else:messagebox.showinfo('暂无报告','完成一次跑车并停车后，会自动生成报告。')

    def close(self):
        if self.thread and self.thread.is_alive():
            self.stop.set();self.state.set('正在关闭串口并保存…');self.root.after(200,self.wait_close)
        else:self.root.destroy()

    def wait_close(self):
        if self.thread and self.thread.is_alive():self.root.after(200,self.wait_close)
        else:self.root.destroy()

if __name__=='__main__':
    root=tk.Tk();App(root);root.mainloop()
