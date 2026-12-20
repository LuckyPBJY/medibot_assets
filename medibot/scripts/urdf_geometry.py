"""Local URDF geometry/FK utilities; supports DAE/STL/OBJ meshes and box collisions."""
from pathlib import Path
import argparse,copy,json,hashlib,xml.etree.ElementTree as ET
import numpy as np,trimesh
from scipy.spatial.transform import Rotation
HERE=Path(__file__).resolve().parent
URDF=HERE.parent/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf'
NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}
def nums(s):return np.fromstring(s,sep=' ')
def origin(el):
 T=np.eye(4)
 if el is not None:
  T[:3,3]=nums(el.get('xyz','0 0 0'));T[:3,:3]=Rotation.from_euler('xyz',nums(el.get('rpy','0 0 0'))).as_matrix()
 return T
def dae_points(path):
 r=ET.parse(path).getroot();geometry={}
 for g in r.findall('c:library_geometries/c:geometry',NS):
  me=g.find('c:mesh',NS);arrays={}
  for source in me.findall('c:source',NS):
   a=source.find('c:float_array',NS);access=source.find('c:technique_common/c:accessor',NS)
   if a is not None and a.text:
    stride=int(access.get('stride','1'));offset=int(access.get('offset','0'));raw=nums(a.text)
    # Some ImageToStl-exported v10 files put the float count in accessor.count.
    count=min(int(access.get('count')),(len(raw)-offset)//stride)
    arrays[source.get('id')]=raw[offset:offset+count*stride].reshape(count,stride)[:,:3]
  sources={i.get('source')[1:] for i in me.findall('c:vertices/c:input',NS) if i.get('semantic')=='POSITION'}
  geometry[g.get('id')]=np.vstack([arrays[x] for x in sources])
 node_by_id={n.get('id'):n for n in r.findall('.//c:node',NS) if n.get('id')};cloud=[]
 def walk(node,parent):
  T=np.eye(4)
  for ch in node:
   tag=ch.tag.split('}')[-1];v=nums(ch.text or '')
   M=np.eye(4)
   if tag=='matrix':M=v.reshape(4,4)
   elif tag=='translate':M[:3,3]=v
   elif tag=='scale':M[:3,:3]=np.diag(v)
   elif tag=='rotate':M[:3,:3]=Rotation.from_rotvec(v[:3]*np.deg2rad(v[3])).as_matrix()
   else:continue
   T=T@M
  T=parent@T
  for inst in node.findall('c:instance_geometry',NS):
   pts=geometry[inst.get('url')[1:]];cloud.append(pts@T[:3,:3].T+T[:3,3])
  for ch in node.findall('c:node',NS):walk(ch,T)
  for inst in node.findall('c:instance_node',NS):walk(node_by_id[inst.get('url')[1:]],T)
 ref=r.find('c:scene/c:instance_visual_scene',NS).get('url')[1:]
 visual=next(v for v in r.findall('c:library_visual_scenes/c:visual_scene',NS) if v.get('id')==ref)
 for node in visual.findall('c:node',NS):walk(node,np.eye(4))
 unit=r.find('c:asset/c:unit',NS);unit=float(unit.get('meter','1')) if unit is not None else 1
 assert np.isclose(unit,1),'Non-metre COLLADA requires explicit importer convention handling'
 return np.vstack(cloud)
_cache={}
def points(path):
 path=path.resolve()
 if path not in _cache:
  _cache[path]=dae_points(path) if path.suffix.lower()=='.dae' else np.asarray(trimesh.load(str(path),force='mesh',process=False).vertices)
 return _cache[path]
def measure(root):
 links={l.get('name'):l for l in root.findall('link')};joints=root.findall('joint');children={j.find('child').get('link') for j in joints};roots=set(links)-children
 assert len(roots)==1,roots
 world={next(iter(roots)):np.eye(4)};todo=list(joints)
 while todo:
  pending=[]
  for j in todo:
   p=j.find('parent').get('link');c=j.find('child').get('link')
   if p in world:world[c]=world[p]@origin(j.find('origin'))
   else:pending.append(j)
  assert len(pending)<len(todo),'Disconnected or cyclic URDF'
  todo=pending
 results={};part_bounds={}
 for kind in ['visual','collision']:
  per={}
  for name,link in links.items():
   cloud=[]
   for element in link.findall(kind):
    mesh=element.find('geometry/mesh')
    if mesh is not None:
     file=URDF.parent/mesh.get('filename');assert file.exists(),file
     vs=points(file)*nums(mesh.get('scale','1 1 1'))
    else:
     box=element.find('geometry/box');assert box is not None, 'Unsupported primitive'
     vs=np.array([[x,y,z] for x in [-.5,.5] for y in [-.5,.5] for z in [-.5,.5]])*nums(box.get('size'))
    T=world[name]@origin(element.find('origin'));cloud.append(vs@T[:3,:3].T+T[:3,3])
   if cloud:
    pts=np.vstack(cloud);per[name]=[pts.min(axis=0).tolist(),pts.max(axis=0).tolist()]
  lo=np.min([v[0] for v in per.values()],axis=0);hi=np.max([v[1] for v in per.values()],axis=0)
  results[kind]={'bounds_in_base_link_m':[lo.tolist(),hi.tolist()],'height_m':float(hi[2]-lo[2]),'lowest_link':min(per,key=lambda n:per[n][0][2]),'highest_link':max(per,key=lambda n:per[n][1][2])};part_bounds[kind]=per
 # Use the envelope of both visuals and collisions to ensure neither exceeds the target.
 lo=np.minimum(results['visual']['bounds_in_base_link_m'][0],results['collision']['bounds_in_base_link_m'][0]);hi=np.maximum(results['visual']['bounds_in_base_link_m'][1],results['collision']['bounds_in_base_link_m'][1])
 results['assembly_height_m']=float(hi[2]-lo[2]);results['base_link_height_above_ground_m']=float(-lo[2]);results['part_bounds_m']=part_bounds
 return results

def scaled(root,factor):
 root=copy.deepcopy(root)
 def scale_attr(el,key,power=1):
  if el is not None and key in el.attrib:el.set(key,' '.join(format(float(x)*factor**power,'.12g') for x in el.get(key).split()))
 for el in root.iter('origin'):scale_attr(el,'xyz')
 for el in root.iter('mesh'):
  if 'scale' not in el.attrib:el.set('scale','1 1 1')
  scale_attr(el,'scale')
 for el in root.iter('mass'):scale_attr(el,'value',3)
 for el in root.iter('inertia'):
  for key in ['ixx','ixy','ixz','iyy','iyz','izz']:scale_attr(el,key,5)
 for joint in root.findall('joint'):
  if joint.get('type')=='prismatic':
   for key in ['lower','upper','velocity']:scale_attr(joint.find('limit'),key)
 return root
