"""Screen the demonstrated arm motions and vertical lift against non-adjacent robot links."""
import runpy,itertools,json
from pathlib import Path
import numpy as np,fcl
from robot_grasp_kinematics import trajectory
D=Path(__file__).resolve().parent
v=runpy.run_path(str(D/'validate_robot_collision_geometry.py'));shapes=v['shapes'];fk=v['fk'];find=v['find'];adj=v['adjacent'];out=[]
opened={f'openarm_{s}_finger_joint{i}':.03 for s in ['left','right'] for i in [1,2]}
cases=[]
for s in ['left','right']:
 for i in range(1,8):cases.append((f'{s}_joint{i}',{**opened,f'openarm_{s}_joint{i}':-.15 if i==2 and s=='left' else .15}))
lift=trajectory(steps=11)
for k in range(11):
 q={f'openarm_{s}_finger_joint{i}':.022 for s in ['left','right'] for i in [1,2]}
 for names,values in lift.values():q.update(dict(zip(names,values[k])))
 cases.append((f'vertical_lift_{k}',q))
for name,q in cases:
 w=fk(q);objects={};boxes={}
 for link,parts in shapes.items():
  points=[];objects[link]=[]
  for shape,t,bounds in parts:
   T=w[link]@t;objects[link].append(fcl.CollisionObject(shape,fcl.Transform(T[:3,:3],T[:3,3])));corners=np.array(list(itertools.product(*zip(bounds[0],bounds[1]))));points.append(corners@T[:3,:3].T+T[:3,3])
  if points:
   p=np.vstack(points);boxes[link]=[p.min(0),p.max(0)]
 hits=[]
 for a,b in itertools.combinations(boxes,2):
  if find(a)==find(b) or frozenset([find(a),find(b)]) in adj:continue
  if np.any(boxes[a][1]<boxes[b][0]) or np.any(boxes[b][1]<boxes[a][0]):continue
  depth=0.
  for aa,bb in itertools.product(objects[a],objects[b]):
   res=fcl.CollisionResult();fcl.collide(aa,bb,fcl.CollisionRequest(num_max_contacts=4,enable_contact=True),res)
   if res.is_collision:depth=max(depth,max((c.penetration_depth for c in res.contacts),default=0))
  if depth>.0005:hits.append({'a':a,'b':b,'depth_m':float(depth)})
 out.append({'pose':name,'contacts':hits})
report={'urdf_sha256':v['report']['result_sha256'],'sampled_poses':len(cases),'non_adjacent_collisions':[{'pose':x['pose'],**h} for x in out for h in x['contacts']],'poses':out,'filter_policy':v['out']['filter_policy'],'scope':'Sampled demonstrated motions; no exhaustive workspace proof.'}
(D.parents[0]/'analysis/robot_collision/motion_collision_validation.json').write_text(json.dumps(report,indent=2));print('MOTION_COLLISION_SCREEN',len(cases),report['non_adjacent_collisions'])
assert not report['non_adjacent_collisions']
