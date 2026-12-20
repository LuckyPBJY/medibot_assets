"""Plan video samples with unmodified contact rollouts in ward-local coordinates."""
from pathlib import Path
import numpy as np
from fleet_routes import room_transform
out=Path(__file__).resolve().parents[2]/'analysis/delivery'
def load(name):
    return np.load(out/(name+'.npy'))
def schedule(n,part):
    raw=load('episode_01')
    if part=='bed':
        a=room_transform(raw[2493:],n)
        for i,row in enumerate(a):
            u=min(1.,i/40.)
            label=['放下提篮','取出药盒','取出吊瓶','调整站位','夹起吊瓶','对准挂钩','穿环挂瓶','松爪撤离'][sum(i>=t for t in [210,423,670,854,1033,1287,1433])]
            yield row,1-u*u*(3-2*u),64-7*np.clip((i-1000)/90,0,1),f'病房 0{n}  ·  '+label
    if part=='out':
        a=load('outbound'+str(n))
        assert np.linalg.norm(a[-1,:2]-room_transform(raw[2492],n)[:2])<.06
        assert a[:,35].min()>.58
        for i,row in enumerate(a[::4]):
            u=min(1.,i/24)
            yield row,u*u*(3-2*u),64,f'前往 0{n} 号病房   ×4'
    if part=='return':
        first=room_transform(np.concatenate([load('empty')[1115:],load('back2')[:131]]),n)
        a=np.concatenate([load('back2')[131:1081],load('back3')]) if n==1 else load('return'+str(n))
        assert np.linalg.norm(a[-1,:2]-[8.78,2.36])<.06
        assert a[:,35].min()>.58
        for i,row in enumerate(first):
            yield row,0,57+7*min(1.,i/75),f'病房 0{n}  ·  回收提篮'
        a=a[::5]
        for i,row in enumerate(a):
            u=min(1.,i/24,(len(a)-i)/24)
            yield row,u*u*(3-2*u),64,'返回药房   ×5'
        for row in load('returned')[920:]:
            row[36:42]=a[-1,36:42]
            row[46:54]=a[-1,46:54]
            yield row,0,64,'药房  ·  放回提篮'
