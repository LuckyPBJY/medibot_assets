"""URDF-based, vertical constant-orientation test lift; no object attachment."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
import urdf_geometry as g
root=ET.parse(Path(__file__).resolve().parents[1]/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf').getroot()
joints=root.findall('joint')
def fk(q):
 w={'base_link':np.eye(4)};pending=joints[:]
 while pending:
  rest=[]
  for j in pending:
   a=j.find('parent').get('link');b=j.find('child').get('link')
   if a not in w:rest.append(j);continue
   t=g.origin(j.find('origin'));v=q.get(j.get('name'),0);m=np.eye(4)
   if j.get('type')=='revolute':m[:3,:3]=Rotation.from_rotvec(g.nums(j.find('axis').get('xyz'))*v).as_matrix()
   w[b]=w[a]@t@m
  pending=rest
 return w

def trajectory(height=.07,steps=121):
 result={};zero=fk({})
 for side in ['left','right']:
  names=[f'openarm_{side}_joint{i}' for i in range(1,8)];js=[root.find(f"joint[@name='{n}']") for n in names];lo=np.array([float(j.find('limit').get('lower')) for j in js]);hi=np.array([float(j.find('limit').get('upper')) for j in js]);base=zero[f'openarm_{side}_hand'];seed=np.array([.1 if side=='left' else -.1,0,0,.2,0,0,.1 if side=='left' else -.1]);sol=[]
  for z in np.linspace(0,height,steps):
   target=base.copy();target[2,3]+=z
   def err(q):
    t=fk(dict(zip(names,q)))[f'openarm_{side}_hand'];return np.r_[(t[:3,3]-target[:3,3])*5,Rotation.from_matrix(target[:3,:3].T@t[:3,:3]).as_rotvec()]
   opt=least_squares(err,np.clip(seed,lo+1e-8,hi-1e-8),bounds=(lo,hi),max_nfev=100,gtol=1e-10,ftol=1e-10,xtol=1e-10);assert np.linalg.norm(err(opt.x))<.003,(side,z,opt.fun);seed=opt.x;sol.append(seed.copy())
  result[side]=(names,np.array(sol))
 return result
if __name__=='__main__':
 for side,(names,q) in trajectory().items():print(side,q[-1])
