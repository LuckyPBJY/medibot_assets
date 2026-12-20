"""Check mounts directly against both moving fingers, without adjacency filtering."""
from pathlib import Path
import runpy,json,itertools
import numpy as np,fcl
D=Path(__file__).resolve().parent;v=runpy.run_path(str(D/'validate_robot_collision_geometry.py'));minimum=1e6;worst=None;contacts=[];count=0
limit=float(v['root'].find("joint[@name='openarm_left_finger_joint1']/limit").get('upper'))
for value in np.linspace(0,limit,25):
 q={f'openarm_{s}_finger_joint{i}':float(value) for s in ['left','right'] for i in [1,2]};w=v['fk'](q)
 for side in ['left','right']:
  for suffix,finger in itertools.product(['base','bracket'],['left','right']):
   a=f'openarm_{side}_d405_mount_{suffix}';b=f'openarm_{side}_{finger}_finger'
   for (sa,ta,_),(sb,tb,_) in itertools.product(v['shapes'][a],v['shapes'][b]):
    A=w[a]@ta;B=w[b]@tb;oa=fcl.CollisionObject(sa,fcl.Transform(A[:3,:3],A[:3,3]));ob=fcl.CollisionObject(sb,fcl.Transform(B[:3,:3],B[:3,3]));res=fcl.DistanceResult();distance=fcl.distance(oa,ob,fcl.DistanceRequest(),res);count+=1
    if distance<minimum:minimum=float(distance);worst={'mount':a,'finger':b,'joint_travel_m':float(value)}
    if distance<0:contacts.append({'mount':a,'finger':b,'joint_travel_m':float(value)})
report={'urdf_sha256':v['report']['result_sha256'],'finger_travel_range_m':[0,limit],'sampled_openings':25,'tested_shape_pairs':count,'adjacency_filter_used':False,'minimum_clearance_m':minimum,'closest_pair':worst,'contacts':contacts}
(D.parent/'analysis/d405_mount/gripper_clearance.json').write_text(json.dumps(report,indent=2));print('D405_GRIPPER_CLEARANCE',minimum,'m',contacts);assert minimum>.001 and not contacts
