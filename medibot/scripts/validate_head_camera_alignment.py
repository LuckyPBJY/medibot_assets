"""Fit mating hole circles directly from delivered STL and verify actual URDF joints."""
from pathlib import Path
import json,hashlib,xml.etree.ElementTree as ET
import numpy as np,trimesh,networkx as nx
from scipy.spatial.transform import Rotation
from scipy.optimize import linear_sum_assignment
R=Path(__file__).resolve().parents[1];A=R/'assets/head_camera_mount';O=R/'analysis/head_camera_mount';P=R/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf'
def circles(mesh,axis,plane,radius):
 faces=mesh.faces[np.all(np.abs(mesh.triangles[:,:,axis]-plane)<.00002,axis=1)];assert len(faces),(axis,plane)
 edges=np.sort(np.vstack([faces[:,[0,1]],faces[:,[1,2]],faces[:,[2,0]]]),axis=1);edges=edges[trimesh.grouping.group_rows(edges,require_count=1)];graph=nx.Graph();graph.add_edges_from(edges);indices=[i for i in range(3) if i!=axis];out=[]
 for nodes in nx.connected_components(graph):
  v=mesh.vertices[list(nodes)][:,indices];x=np.linalg.lstsq(np.c_[2*v,np.ones(len(v))],np.sum(v*v,axis=1),rcond=None)[0];r=np.sqrt(max(0,x[2]+np.sum(x[:2]**2)));res=float(np.max(np.abs(np.linalg.norm(v-x[:2],axis=1)-r)))
  if abs(r-radius)<.002 and res<.002:
   point=np.zeros(3);point[axis]=plane;point[indices]=x[:2];out.append({'centre_native_mm':point.tolist(),'radius_mm':float(r),'circle_fit_error_mm':res})
 return out
body=trimesh.load(A/'openarm_body_thickened.stl',force='mesh');main=trimesh.load(A/'bracket_main.stl',force='mesh');seat=trimesh.load(A/'bracket_camera_seat.stl',force='mesh');root=ET.parse(P).getroot();unit=float(root.find("link[@name='openarm_head_thickened_shell']/visual/geometry/mesh").get('scale').split()[0])
j=root.find("joint[@name='openarm_head_bracket_joint']");shift=np.fromstring(j.find('origin').get('xyz'),sep=' ')/unit;assert np.allclose(np.fromstring(j.find('origin').get('rpy'),sep=' '),0)
a=circles(body,2,body.bounds[1,2],1.65);b=circles(main,2,778,2.25);assert len(a)==len(b)==4
pa=np.array([x['centre_native_mm'] for x in a]);pb=np.array([x['centre_native_mm'] for x in b])+shift;cost=np.linalg.norm(pa[:,None,:]-pb[None,:,:],axis=2);rows,cols=linear_sum_assignment(cost);err=cost[rows,cols];assert err.max()<.001,err
seatj=root.find("joint[@name='openarm_head_camera_seat_joint']");rpy=np.fromstring(seatj.find('origin').get('rpy'),sep=' ');translation=np.fromstring(seatj.find('origin').get('xyz'),sep=' ')/unit;rotation=Rotation.from_euler('xyz',rpy);assert abs(np.rad2deg(rpy[0])-155)<1e-8
hinge_main=circles(main,1,-13.5,2.25)+circles(main,1,13.5,1.65);assert len(hinge_main)==2,hinge_main
hinge_seat=circles(seat,0,-43.4,2.25)+circles(seat,0,-3.4,2.25);assert len(hinge_seat)==2,hinge_seat
axis=rotation.apply([1,0,0]);axis/=np.linalg.norm(axis);assert abs(np.dot(axis,[0,1,0]))>1-1e-10
origin=np.array([16.6,0,1154]);hinge_errors=[]
for item in hinge_seat:
 point=rotation.apply(item['centre_native_mm'])+translation;distance=float(np.linalg.norm(np.cross(point-origin,axis)));hinge_errors.append(distance);assert distance<.001
for item in hinge_main:
 point=np.array(item['centre_native_mm']);assert np.linalg.norm(np.cross(point-origin,axis))<.001
report={'urdf_sha256':hashlib.sha256(P.read_bytes()).hexdigest(),'base_four_holes':{'shell_holes':a,'bracket_holes':b,'centre_errors_mm':err.tolist(),'max_error_mm':float(err.max()),'axis_alignment_abs_dot':1.,'mating_plane_gap_mm':float(abs(pb[0,2]-pa[0,2]))},'hinge':{'seat_holes':hinge_seat,'main_holes':hinge_main,'seat_axis_in_main':axis.tolist(),'seat_centre_to_main_hinge_axis_errors_mm':hinge_errors,'max_axis_offset_mm':max(hinge_errors)},'seat_tilt_deg':float(np.rad2deg(rpy[0])),'units':'Errors expressed in native CAD millimetres; combined URDF uniformly scales these accessory coordinates to match existing OpenArm.'}
(O/'screw_alignment.json').write_text(json.dumps(report,indent=2));print('HEAD_HOLE_ALIGNMENT_PASSED','base max mm',float(err.max()),'hinge max mm',max(hinge_errors),'tilt',float(np.rad2deg(rpy[0])))
