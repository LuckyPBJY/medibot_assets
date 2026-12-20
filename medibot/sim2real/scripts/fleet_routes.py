"""Generate distinct wheel-driven navigation segments for the symmetric wards."""
import numpy as np
def room_transform(rows,n):
    rows=rows.copy()
    sign=1 if n<=2 else -1
    shift=np.array([(-3.5 if n%2 else 3.5)+sign*3.5,0.,0.])
    for i in [0,33,36,39]:
        rows[...,i:i+2]*=sign
        rows[...,i:i+3]+=shift
    if sign<0:
        for i in [3,42,46,50]:
            old=rows[...,i:i+4].copy()
            rows[...,i:i+4]=old[...,[3,2,1,0]]*[-1,-1,1,1]
    return rows

def trip(n,returning=False):
    global advance
    sign=1 if n<=2 else -1
    x=[-5.35,1.65,-1.65,5.35][n-1]
    north=sign*np.pi/2
    inward=0 if sign==1 else np.pi
    advance=normal_step
    preload(0)
    if returning:
        initial=room_transform(np.load(OUT/'back2.npy')[130],n)
        route=[(1,sign*3.25,north,.45),(2,inward),(0,x,inward,.75),(2,north),(1,0,north,.8),(2,0),(0,8.78,0,.86),(2,np.pi/2),(1,2.36,np.pi/2,.63)]
    else:
        initial=np.load(OUT/'episode_01.npy')[701]
        route=[(1,0,np.pi/2,.8),(2,np.pi),(0,x,np.pi,1.05),(2,north),(1,sign*3.5,north,.75),(2,inward),(0,x+sign*4.27,inward,.75),(2,north),(1,sign*3.77,north,.35)]
    resume(initial)
    advance=reinforced_step
    label=('return' if returning else 'outbound')+str(n)
    for args in route:
        nav.move(*args)
        print('ROUTE',label,nav.pose(),local()[0].round(4),flush=True)
        np.save(OUT/(label+'.npy'),samples)
        if local()[0][0,2]<.24: raise RuntimeError('basket dropped '+label)
    print('READY',label,len(samples),flush=True)
    advance=normal_step
    preload(0)

def dock_retry(n,index,speed,effort):
    global advance
    f=OUT/f'outbound{n}.npy'
    backup=OUT/f'route{n}_initial.npy'
    if not backup.exists():np.save(backup,np.load(f))
    a=np.load(backup)
    def steady():
        preload(effort)
        normal_step()
    advance=steady
    resume(a[index])
    nav.move(1,-3.77,-np.pi/2,speed)
    trial=np.concatenate((a[:index+1],samples))
    print('DOCK TEST',n,trial[:,35].min(),local()[0],flush=True)
    if trial[:,35].min()>.58:np.save(f,trial)
    advance=normal_step
    preload(0)
