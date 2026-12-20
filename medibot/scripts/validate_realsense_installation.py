"""Check rear mounting holes, optical frames and wrist camera/finger clearance."""
from pathlib import Path
import json,runpy,itertools,hashlib
import numpy as np,trimesh,fcl
from scipy.spatial.transform import Rotation
D=Path(__file__).resolve().parent;R=D.parent;A=R/'assets/realsense';O=R/'analysis/realsense_installation';a=runpy.run_path(str(D/'validate_head_camera_alignment.py'));circles=a['circles'];v=runpy.run_path(str(D/'validate_robot_collision_geometry.py'));unit=a['unit'];s=unit/.001
root=v['root'];cameras=json.loads((O/'installation.json').read_text());data={}
for model,file in [('d405','d405.stl'),('d435i','d435.dae')]:
 m=trimesh.load(A/'meshes'/file,force='scene').to_geometry();m.merge_vertices(merge_norm=True,merge_tex=True)
 if model=='d435i':m.vertices*=1000
 holes=circles(m,2,-23 if model=='d405' else -25.05,1.25);assert len(holes)==2,(model,holes);data[model]=holes
N=np.array([0,.597625146975521,.801775644243754]);C=np.array([0,-83.4805806698725,-3.59782529914463]);mounts=[]
for camera in cameras['cameras']:
 name=camera['camera'];model=camera['model'];j=root.find(f"joint[@name='{name}_mount_joint']");T=v['g'].origin(j.find('origin'));errors=[];axis=T[:3,:3]@np.array([0,0,1]);target_axis=N if model=='d405' else np.array([0,0,1])
 assert abs(axis@target_axis)>1-1e-10
 for h in data[model]:
  point=T[:3,:3]@(np.array(h['centre_native_mm'])*.001)+T[:3,3]
  if model=='d405':
   target=C*unit+np.array([np.sign(h['centre_native_mm'][0])*10*unit,0,0])+2*unit*N
  else:target=np.array([-23.4+np.sign(h['centre_native_mm'][0])*22.5,0,4])*unit
  delta=point-target;errors.append(float(np.linalg.norm(delta-axis*(axis@delta))*1000));assert abs(delta@axis)<1e-8
 margin=(camera['mount_hole_diameter_mm']-3)/2-max(errors);assert margin>0
 mounts.append({'camera':name,'thread_hole_fits':data[model],'centre_offsets_mm':errors,'minimum_M3_clearance_margin_mm':margin,'axis_abs_dot':float(abs(axis@target_axis))})
# Fixed-neighbour collision filtering intentionally disabled for camera/finger checks.
closest=1e6;pair=None;count=0
limit=float(root.find("joint[@name='openarm_left_finger_joint1']/limit").get('upper'))
for opening in np.linspace(0,limit,25):
 q={f'openarm_{side}_finger_joint{i}':float(opening) for side in ['left','right'] for i in [1,2]};w=v['fk'](q)
 for side in ['left','right']:
  ca=f'realsense_{side}_d405_housing'
  for finger in ['left','right']:
   cb=f'openarm_{side}_{finger}_finger'
   for (sa,ta,_),(sb,tb,_) in itertools.product(v['shapes'][ca],v['shapes'][cb]):
    aa=w[ca]@ta;bb=w[cb]@tb;oa=fcl.CollisionObject(sa,fcl.Transform(aa[:3,:3],aa[:3,3]));ob=fcl.CollisionObject(sb,fcl.Transform(bb[:3,:3],bb[:3,3]));res=fcl.DistanceResult();distance=fcl.distance(oa,ob,fcl.DistanceRequest(),res);count+=1
    if distance<closest:closest=float(distance);pair={'camera':ca,'finger':cb,'opening_m':float(opening)}
assert closest>.001,(closest,pair)
# Official source camera_link translation relative to bottom screw frame is reproduced.
w=v['fk']({});nominal=[]
for camera in cameras['cameras']:
 name=camera['camera'];model=camera['model'];T=np.linalg.inv(w[name+'_bottom_screw_frame'])@w[name+'_link'];expected=np.array([.01085,.009,.021]) if model=='d405' else np.array([.0106,.0175,.0125]);assert np.allclose(T[:3,3],expected,atol=1e-11)
 opt=w[name+'_depth_optical_frame'];housing=w[name+'_housing'];axis_world=housing[:3,:3]@np.array([0,0,1]);assert np.allclose(opt[:3,2],axis_world,atol=1e-10)
 nominal.append({'camera':name,'screw_to_camera_link_xyz_m':T[:3,3].tolist(),'optical_forward_direction_base':opt[:3,2].tolist()})
report={'urdf_sha256':hashlib.sha256(v['P'].read_bytes()).hexdigest(),'mount_holes':mounts,'nominal_frame_checks':nominal,'finger_opening_samples':25,'finger_collision_shape_pairs':count,'camera_finger_minimum_clearance_m':closest,'closest_pair':pair,'adjacency_filter_used_for_camera_finger_check':False,'camera_nominal_dimensions_retained':True}
(O/'geometry_validation.json').write_text(json.dumps(report,indent=2));print('REALSENSE_INSTALLATION_VERIFIED','minimum finger gap m',closest,'mount centre offsets mm',[x['centre_offsets_mm'] for x in mounts])
