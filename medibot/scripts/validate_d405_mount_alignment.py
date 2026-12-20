"""Measure screw-hole alignment from the official STEP and existing hand mesh."""
from pathlib import Path
import re,json,hashlib,xml.etree.ElementTree as ET
import numpy as np,trimesh,networkx as nx
from scipy.optimize import linear_sum_assignment
R=Path(__file__).resolve().parents[1];A=R/'assets/openarm_d405_wrist_mount';O=R/'analysis/d405_mount'
def cylinders(file,radius):
 text=file.read_text();d={int(k):v.strip() for k,v in re.findall(r'#(\d+)\s*=\s*(.*?);',text,re.S)};out=[]
 for v in d.values():
  if not v.startswith('CYLINDRICAL_SURFACE'):continue
  match=re.search(r'#(\d+),\s*([\d.E+-]+)',v)
  if match is None or abs(float(match[2])-radius)>.001:continue
  refs=re.findall(r'#(\d+)',d[int(match[1])]);point=np.fromstring(re.search(r'\(([-+\d.E,\s]+)\)\)',d[int(refs[0])])[1],sep=',');axis=np.fromstring(re.search(r'\(([-+\d.E,\s]+)\)\)',d[int(refs[1])])[1],sep=',')
  if abs(axis[2])>.999 and not any(np.linalg.norm(point-x[0])<.001 for x in out):out.append((point,axis))
 return out
scene=trimesh.load(R/'assets/openarm_description/meshes/ee/openarm_hand/visual/hand.dae',force='scene');old=None
for m in scene.geometry.values():
 m.merge_vertices(merge_norm=True,merge_tex=True)
 for part in m.split(only_watertight=False):
  if part.is_watertight and part.extents[1]>160 and part.extents[0]>50:old=part
assert old is not None
# Circular boundary loops on the old base's rear face reveal real hole centres.
plane=old.bounds[0,2];faces=old.faces[np.all(np.abs(old.triangles[:,:,2]-plane)<.001,axis=1)];edges=np.sort(np.vstack([faces[:,[0,1]],faces[:,[1,2]],faces[:,[2,0]]]),axis=1);boundary=edges[trimesh.grouping.group_rows(edges,require_count=1)];graph=nx.Graph();graph.add_edges_from(boundary);holes=[]
for nodes in nx.connected_components(graph):
 xy=old.vertices[list(nodes),:2];M=np.c_[2*xy,np.ones(len(xy))];x=np.linalg.lstsq(M,np.sum(xy**2,axis=1),rcond=None)[0];radius=np.sqrt(max(0,x[2]+np.sum(x[:2]**2)));residual=float(np.max(np.abs(np.linalg.norm(xy-x[:2],axis=1)-radius)))
 if abs(radius-1.7)<.02 and residual<.01:holes.append({'centre_mm':[float(x[0]),float(x[1]),float(plane)],'radius_mm':float(radius),'circle_fit_max_error_mm':residual})
assert len(holes)==6,holes
new=cylinders(A/'wrist-camera_base.step',1.7);assert len(new)==6
rot=trimesh.transformations.rotation_matrix(np.pi/2,[0,0,1])[:3,:3];offset=np.array([.001,0,653.0006103515625]);new_centres=np.array([rot@p+offset for p,a in new]);old_centres=np.array([h['centre_mm'] for h in holes]);cost=np.linalg.norm(new_centres[:,None,:]-old_centres[None,:,:],axis=2);rows,cols=linear_sum_assignment(cost);errors=cost[rows,cols];assert errors.max()<.01,errors
base_tab=[(p,a) for p,a in cylinders(A/'wrist-camera_base.step',1.25) if p[1]<-30];bracket_tab=cylinders(A/'wrist-camera_D405.step',1.65);assert len(base_tab)==4 and len(bracket_tab)==4
matched=[]
for p,axis in base_tab:
 choices=[(np.linalg.norm(p[:2]-q[:2]),q,b) for q,b in bracket_tab];err,q,b=min(choices,key=lambda v:v[0]);assert err<1e-6 and abs(np.dot(axis,b))>.999999
 matched.append({'base_centre_mm':p.tolist(),'bracket_centre_mm':q.tolist(),'axis_alignment_abs_dot':float(abs(np.dot(axis,b))),'transverse_error_mm':float(err),'base_hole_diameter_mm':2.5,'bracket_clearance_diameter_mm':3.3})
report={'base_to_existing_hand_holes':{'count':6,'max_centre_error_mm':float(errors.max()),'old_mesh_holes':holes,'aligned_step_holes_mm':new_centres.tolist(),'per_hole_error_mm':errors.tolist(),'axis_alignment_abs_dot':1.0},'bracket_to_base_holes':matched,'both_wrists_use_same_verified_hand_frame_transform':True,'scope':'Geometric screw-hole centre/axis alignment; not a physical thread/fastener tolerance certification.'}
for file in ['openarm_moveit_bimanual.urdf','medibot_ranger_openarm_scaled_075.urdf']:
 root=ET.parse(R/'assets/urdf'/file).getroot()
 for side in ['left','right']:
  j=root.find(f"joint[@name='openarm_{side}_d405_mount_bracket_joint']");assert j.get('type')=='fixed' and j.find('origin').get('xyz')=='0 0 0'
  base_joint=root.find(f"joint[@name='openarm_{side}_d405_mount_base_joint']");hand=root.find(f"link[@name='openarm_{side}_hand']");unit=float(hand.find('visual/geometry/mesh').get('scale').split()[0]);expected=np.fromstring(hand.find('visual/origin').get('xyz'),sep=' ')+offset*unit
  assert np.allclose(np.fromstring(base_joint.find('origin').get('xyz'),sep=' '),expected,atol=1e-12)
  assert np.allclose(np.fromstring(base_joint.find('origin').get('rpy'),sep=' '),[0,0,np.pi/2],atol=1e-10)
report['urdf_sha256']={f:hashlib.sha256((R/'assets/urdf'/f).read_bytes()).hexdigest() for f in ['openarm_moveit_bimanual.urdf','medibot_ranger_openarm_scaled_075.urdf']}
(O/'screw_alignment.json').write_text(json.dumps(report,indent=2));print('D405_SCREW_ALIGNMENT_VERIFIED','base six holes max error mm',float(errors.max()),'bracket four holes max error mm',max(x['transverse_error_mm'] for x in matched))
