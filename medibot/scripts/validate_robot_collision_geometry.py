"""Check convex payloads, geometry preservation, and non-adjacent self collision with FCL."""
from pathlib import Path
import json,hashlib,xml.etree.ElementTree as ET,itertools
import numpy as np,trimesh,fcl
from scipy.spatial.transform import Rotation
import urdf_geometry as g
R=Path(__file__).resolve().parents[1];P=R/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf';O=R/'analysis/robot_collision';root=ET.parse(P).getroot();report=json.loads((O/'optimization.json').read_text());assert hashlib.sha256(P.read_bytes()).hexdigest()==report['result_sha256']
links={l.get('name'):l for l in root.findall('link')};joints=root.findall('joint');shapes={};triangles=0;unique_files={}
for name,link in links.items():
 parts=[]
 for c in link.findall('collision'):
  mesh=c.find('geometry/mesh')
  if mesh is not None:
   path=(P.parent/mesh.get('filename')).resolve();assert path.is_relative_to(R/'assets');m=trimesh.load(path,force='mesh');assert m.is_convex and m.is_watertight,(name,path);assert np.allclose(g.nums(mesh.get('scale')),1);assert len(m.vertices)<=255
   faces=np.c_[np.full(len(m.faces),3),m.faces].reshape(-1).astype(np.int32);shape=fcl.Convex(np.asarray(m.vertices,dtype=np.float64),len(m.faces),faces);bounds=m.bounds;triangles+=len(m.faces);unique_files[str(path)]=len(m.faces)
  else:
   dims=g.nums(c.find('geometry/box').get('size'));shape=fcl.Box(*dims);bounds=np.array([-dims/2,dims/2])
  parts.append((shape,g.origin(c.find('origin')),bounds))
 shapes[name]=parts
# Fixed joints are a single rigid assembly; direct neighbouring assemblies have designed joints.
parent={n:n for n in links}
def find(n):
 while parent[n]!=n:parent[n]=parent[parent[n]];n=parent[n]
 return n
for j in joints:
 if j.get('type')=='fixed':parent[find(j.find('child').get('link'))]=find(j.find('parent').get('link'))
adjacent={frozenset([find(j.find('child').get('link')),find(j.find('parent').get('link'))]) for j in joints}
def fk(q):
 world={'base_link':np.eye(4)};pending=joints[:]
 while pending:
  rest=[]
  for j in pending:
   p=j.find('parent').get('link');c=j.find('child').get('link')
   if p not in world:rest.append(j);continue
   T=world[p]@g.origin(j.find('origin'));motion=np.eye(4);value=q.get(j.get('name'),0)
   if j.get('type') in ['revolute','continuous']:motion[:3,:3]=Rotation.from_rotvec(g.nums(j.find('axis').get('xyz'))*value).as_matrix()
   elif j.get('type')=='prismatic':motion[:3,3]=g.nums(j.find('axis').get('xyz'))*value
   world[c]=T@motion
  assert len(rest)<len(pending);pending=rest
 return world
cases=[('zero',{}),('grippers_open',{f'openarm_{side}_finger_joint{i}':.03 for side in ['left','right'] for i in [1,2]}),('elbows_bent',{**{f'openarm_{side}_finger_joint{i}':.02 for side in ['left','right'] for i in [1,2]},'openarm_left_joint4':.30,'openarm_right_joint4':.30})]
results=[]
for case,q in cases:
 w=fk(q);objects={};boxes={}
 for name,parts in shapes.items():
  objects[name]=[];points=[]
  for shape,T,bounds in parts:
   T=w[name]@T;objects[name].append(fcl.CollisionObject(shape,fcl.Transform(T[:3,:3],T[:3,3])));corners=np.array(list(itertools.product(*zip(bounds[0],bounds[1]))));points.append(corners@T[:3,:3].T+T[:3,3])
  if points:
   a=np.vstack(points);boxes[name]=[a.min(0),a.max(0)]
 collisions=[];tested=0
 for a,b in itertools.combinations(boxes,2):
  if find(a)==find(b) or frozenset([find(a),find(b)]) in adjacent:continue
  if np.any(boxes[a][1]<boxes[b][0]) or np.any(boxes[b][1]<boxes[a][0]):continue
  depth=0
  for oa,ob in itertools.product(objects[a],objects[b]):
   tested+=1;res=fcl.CollisionResult();fcl.collide(oa,ob,fcl.CollisionRequest(num_max_contacts=8,enable_contact=True),res)
   if res.is_collision:depth=max(depth,max((c.penetration_depth for c in res.contacts),default=0))
  if depth>.0005:collisions.append({'a':a,'b':b,'penetration_m':float(depth)})
 results.append({'case':case,'tested_convex_pairs':tested,'non_adjacent_contacts':collisions});print('COLLISION_POSE_SCREEN',case,len(collisions),collisions[:8],flush=True)
# Actual exported triangles rather than pre-decimation counts.
report['actual_total_mesh_triangles_in_robot']=triangles;report['actual_unique_mesh_triangles']=sum(unique_files.values());report['actual_unique_mesh_files']=len(unique_files)
for data in report['decomposition'].values():
 parts=[trimesh.load(R/'assets/collision_optimized'/f,force='mesh') for f in data['convex_parts']];v=np.vstack([p.vertices for p in parts]);data['output_triangles']=sum(len(p.faces) for p in parts);data['output_bounds_m']=[v.min(0).tolist(),v.max(0).tolist()];data['max_bbox_error_m']=float(np.abs(np.array(data['output_bounds_m'])-data['source_bounds_m']).max())
(O/'optimization.json').write_text(json.dumps(report,indent=2));out={'source_urdf_sha256':report['result_sha256'],'all_convex_meshes_valid':True,'collision_meshes_all_metres_without_negative_scale':True,'pose_screens':results,'collision_triangle_count':triangles,'filter_policy':'same fixed assembly and directly adjacent joint assemblies excluded; other link pairs tested','unexpected_contacts':[{'case':c['case'],**p} for c in results for p in c['non_adjacent_contacts']]};(O/'geometry_validation.json').write_text(json.dumps(out,indent=2));print('ROBOT_COLLISION_GEOMETRY_CHECKS_WRITTEN',flush=True)
