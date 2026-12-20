"""Independent live Isaac RGB window; UI stalls never block physical feedback."""
from pathlib import Path
import argparse,json,time,tkinter as tk,subprocess,sys
from PIL import Image,ImageTk

def main():
    parser=argparse.ArgumentParser();parser.add_argument('image');args=parser.parse_args()
    path=Path(args.image);root=tk.Tk();root.title('Medibot — Pico / Isaac Sim Live')
    canvas=tk.Label(root,bg='#182027');canvas.pack()
    status=tk.Label(root,text='等待仿真画面 / Waiting for Isaac Sim',font=('Sans',12));status.pack(pady=4)
    control=tk.Label(root,text='正在检查控制器',font=('Sans',11));control.pack()
    recovery=None;recovery_message=None
    def recover():
        nonlocal recovery,recovery_message
        if recovery is not None and recovery.poll() is None:return
        folder=Path(__file__).resolve().parent
        recovery=subprocess.Popen([sys.executable,str(folder/'humble_exec.py'),'--','python3',
            '/workspace/medibot/sim2real/scripts/recover_pico_control.py'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        button.configure(state='disabled',text='正在恢复…')
        recovery_message=None
    button=tk.Button(root,text='恢复控制',command=recover);button.pack(pady=3)
    tk.Label(root,text='X / A：左 / 右臂准备姿态    握把：跟随    扳机：夹爪\n左摇杆：前后    右摇杆：旋转    关闭此窗口停止本次仿真',font=('Sans',11)).pack(padx=10,pady=5)
    previous=None
    def update():
        nonlocal previous,recovery,recovery_message
        try:
            stamp=path.stat().st_mtime_ns
            if stamp!=previous:
                with Image.open(path) as source:picture=ImageTk.PhotoImage(source.copy())
                canvas.configure(image=picture);canvas.image=picture;previous=stamp
            data=json.loads((path.parent/'live_xr_status.json').read_text())
            connected=data['connected'] and time.monotonic()-data['reported_monotonic_s']<.5
            status.configure(text='Pico 已连接 / Connected' if connected else '等待 Pico 连接 / Waiting for Pico',fg='#16804b' if connected else '#a06a18')
        except (OSError,ValueError,KeyError):pass
        try:
            data=json.loads((path.parent/'control_status.json').read_text())
            fresh=time.monotonic()-data['reported_monotonic_s']<.5
            if data['fault_latched']:text='控制器已停用：请松开握把，点击“恢复控制”';color='#b02020'
            elif not fresh or not data['feedback_fresh']:text='物理反馈暂不可用，请等待';color='#b02020'
            else:text='控制器保护正常';color='#16804b'
            if recovery_message is not None and not recovery_message['success']:
                text='恢复失败：'+recovery_message['message'];color='#b02020'
            control.configure(text=text,fg=color)
        except (OSError,ValueError,KeyError):control.configure(text='等待控制器状态',fg='#a06a18')
        if recovery is not None and recovery.poll() is not None:
            button.configure(state='normal',text='恢复控制')
            try:recovery_message=json.loads((path.parent/'recovery_result.json').read_text())
            except (OSError,ValueError):recovery_message={'success':False,'message':'恢复程序异常退出，请查看日志'}
            recovery=None
        root.after(50,update)
    update();root.mainloop()
    if recovery is not None and recovery.poll() is None:recovery.terminate()

if __name__=='__main__':main()
