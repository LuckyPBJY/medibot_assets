"""Exact delivered-mesh interference evidence using Manifold; native millimetres.
Run with /home/fsh/.local/venvs/stlrender/bin/python (manifold3d installed).
"""
from pathlib import Path
import json,struct,hashlib
import numpy as np,manifold3d as m
R=Path(__file__).resolve().parents[1];A=R/'assets/head_camera_mount';O=R/'analysis/head_camera_mount'
def load(file):
 raw=(A/file).read_bytes();n=struct.unpack('<I',raw[80:84])[0];tri=np.frombuffer(raw[84:84+50*n],np.uint8).reshape(n,50)[:,12:48].copy().view(np.float32).reshape(-1,3);v,i=np.unique(tri,axis=0,return_inverse=True);part=m.Manifold(m.Mesh(vert_properties=v.astype(np.float32),tri_verts=i.reshape(-1,3).astype(np.uint32)));assert part.status()==m.Error.NoError;return part
body=load('openarm_body_thickened.stl');main=load('bracket_main.stl');seat=load('bracket_camera_seat.stl');aligned=seat.translate((0,0,14)).rotate((155,0,0)).translate((23.4,0,0)).rotate((0,0,90)).translate((16.6,0,1154));intersection=main^aligned;parts=intersection.decompose();extents=[]
for p in parts:
 bb=np.array(p.bounding_box());size=bb[3:]-bb[:3];extents.append({'volume_mm3':p.volume(),'extent_mm':size.tolist()})
install=json.loads((O/'installation.json').read_text());dz=install['bracket_base_flush_shift_mm'];shell_main=(body^main.translate((0,0,dz))).volume()
report={'urdf_sha256':install['result_sha256'],'source_STLs_unmodified':True,'tilt_deg':155,'main_seat_intersection_volume_mm3':intersection.volume(),'intersection_components':len(parts),'maximum_smallest_fragment_extent_mm':max((min(p['extent_mm']) for p in extents),default=0),'shell_main_intersection_volume_mm3':shell_main,'source_teeth_pitch_deg':15,'tilt_is_original_tooth_index':False,'note':'155 degrees is not an original 15-degree tooth index. Delivered meshes have tiny tooth-tip intersections, retained without modifying source parts. This is documented rather than treated as zero interference or a manufacturing/locking certificate.','largest_intersection_fragments':sorted(extents,key=lambda x:x['volume_mm3'],reverse=True)[:6]}
assert intersection.volume()<.02 and shell_main<.01,(intersection.volume(),shell_main)
(O/'mesh_interference.json').write_text(json.dumps(report,indent=2));print('HEAD_MESH_INTERFERENCE_RECORDED',intersection.volume(),shell_main)
