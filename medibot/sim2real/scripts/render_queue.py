"""Render and checkpoint the remaining deliveries in order."""
import subprocess, sys, time
from fleet_timeline import schedule, out, Path
import cv2
def render(n,part,b,e):
    name=f'ward{n}_{part}_{b:04d}'
    log=out/f'r{n}{part}{b}.log'
    length=min(e,len(list(schedule(n,part))))-b
    def valid():
        if not log.exists() or f'DONE {name} {length}' not in log.read_text(errors='ignore'):return False
        video=cv2.VideoCapture(str(out/(name+'.mp4')))
        ok=video.get(7)==length
        video.release()
        return ok
    if valid():return
    print('START',name,length,flush=True)
    with log.open('w') as f:
        subprocess.run([sys.executable,str(Path(__file__).with_name('render_fleet.py')),str(n),part,str(b),str(e)],stdout=f,stderr=subprocess.STDOUT)
    assert valid(),name
    print('FINISHED',name,flush=True)
if __name__=='__main__':
    render(1,'return',0,2000)
    for n in range(2,5):
        render(n,'out',0,2000)
        render(n,'bed',0,770)
        render(n,'bed',770,1538)
        if n<4: render(n,'return',0,2000)
