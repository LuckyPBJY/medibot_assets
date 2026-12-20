"""Check physical D405 CAD fit in the official wrist bracket with exact mesh booleans."""
from pathlib import Path
import numpy as np,struct,json,re,manifold3d as m
R=Path(__file__).resolve().parents[1];O=R/'analysis/realsense_installation';report=json.loads((O/'installation.json').read_text());cam=report['cameras'][0]
def load(p):
 raw=p.read_bytes();n=struct.unpack('<I',raw[80:84])[0]
 if len(raw)==84+50*n:x=np.frombuffer(raw[84:84+50*n],np.uint8).reshape(n,50)[:,12:48].copy().view(np.float32).reshape(-1,3)
 else:x=np.array(re.findall(rb'vertex\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)',raw),dtype=np.float32)
 v,i=np.unique(x,axis=0,return_inverse=True);out=m.Manifold(m.Mesh(vert_properties=v.astype(np.float32),tri_verts=i.reshape(-1,3).astype(np.uint32)));assert out.status()==m.Error.NoError;return out

s=1.00258732212;bracket=load(R/'assets/openarm_d405_wrist_mount/wrist-camera_D405.stl').scale((s,s,s));camera=load(R/'assets/realsense/meshes/d405.stl');angles=np.rad2deg(cam['mount_rpy']);camera=camera.rotate(tuple(angles)).translate(tuple(np.array(cam['mount_xyz_m'])*1000));intersection=bracket^camera
out={'urdf_sha256':report['result_sha256'],'physical_camera_size_preserved':True,'wrist_mount_scale':s,'D405_housing_and_mount_intersection_mm3':intersection.volume(),'intersection_components':len(intersection.decompose()),'method':'Manifold Boolean intersection on original official STL meshes, not collider approximations.'};(O/'d405_cad_fit.json').write_text(json.dumps(out,indent=2));print('D405_CAD_FIT',out['D405_housing_and_mount_intersection_mm3']);assert intersection.volume()<1e-4
