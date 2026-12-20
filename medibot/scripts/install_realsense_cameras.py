"""Install official RealSense D405 x2 and D435i x1 at existing bracket datums.
Cameras retain nominal physical dimensions; mounts retain existing OpenArm scale.
Official nominal ROS/depth/IR/color/optical frames are included. No image plugin.
"""
from pathlib import Path
import copy,json,hashlib,xml.etree.ElementTree as ET
import numpy as np,trimesh
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[1];A=R/'assets/realsense';D=A/'derived';O=R/'analysis/realsense_installation';P=R/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf';D.mkdir(exist_ok=True);O.mkdir(exist_ok=True)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def fixed(root,name,parent,child,xyz=(0,0,0),rpy=(0,0,0)):
 j=ET.SubElement(root,'joint',name=name,type='fixed');ET.SubElement(j,'parent',link=parent);ET.SubElement(j,'child',link=child);ET.SubElement(j,'origin',xyz=' '.join(f'{x:.12g}' for x in xyz),rpy=' '.join(f'{x:.12g}' for x in rpy))
def frame(root,name,parent,xyz=(0,0,0),rpy=(0,0,0)):
 ET.SubElement(root,'link',name=name);fixed(root,name+'_joint',parent,name,xyz,rpy)
def inertial(link,mass,dims):
 centre=np.array([0,0,-dims[2]/2]);a,b,c=dims;I=mass/12*np.array([b*b+c*c,a*a+c*c,a*a+b*b]);i=ET.SubElement(link,'inertial');ET.SubElement(i,'origin',xyz=' '.join(f'{x:.12g}' for x in centre),rpy='0 0 0');ET.SubElement(i,'mass',value=str(mass));ET.SubElement(i,'inertia',ixx=str(I[0]),iyy=str(I[1]),izz=str(I[2]),ixy='0',ixz='0',iyz='0')
# STL has no colors. Preserve the official geometry, adding only cosmetic material regions.
cam=trimesh.load(A/'meshes/d405.stl',force='mesh');centres=cam.triangles_center;lens=np.zeros(len(cam.faces),bool)
for x in [-9,9]:lens|=((centres[:,0]-x)**2+centres[:,1]**2<6.5**2)&(centres[:,2]>-4)
scene=trimesh.Scene()
for name,mask,color in [('housing',~lens,[.53,.56,.59,1]),('optics',lens,[.012,.015,.019,1])]:
 if not mask.any():continue
 m=cam.submesh([np.flatnonzero(mask)],append=True);m.visual=trimesh.visual.TextureVisuals(material=trimesh.visual.material.SimpleMaterial(name='d405_'+name,diffuse=np.round(np.array(color)*255).astype(np.uint8),glossiness=48));scene.add_geometry(m,geom_name=name)
obj,files=trimesh.exchange.obj.export_obj(scene,return_texture=True,include_normals=True,mtl_name='d405_colored.mtl',digits=12);(D/'d405_colored.obj').write_text(obj)
for n,b in files.items():(D/n).write_bytes(b if isinstance(b,bytes) else b.encode())
source=P.read_bytes();root=ET.fromstring(source);before_links={l.get('name'):ET.tostring(l) for l in root.findall('link') if not l.get('name').startswith('realsense_')};before_joints=[ET.tostring(j) for j in root.findall('joint') if not j.get('name').startswith('realsense_')]
for el in list(root):
 if el.tag in ['link','joint'] and el.get('name','').startswith('realsense_'):root.remove(el)
unit=float(root.find("link[@name='openarm_head_camera_seat']/visual/geometry/mesh").get('scale').split()[0]);s=unit/.001
N=np.array([0,.597625146975521,.801775644243754]);C=np.array([0,-83.4805806698725,-3.59782529914463]);rw=Rotation.from_euler('x',-np.arctan2(N[1],N[2]));tw=C*unit+(2*unit+.023)*N
specs=[('left_d405','d405','openarm_left_d405_mount_bracket',tw,rw),('right_d405','d405','openarm_right_d405_mount_bracket',tw,rw),('head_d435i','d435i','openarm_head_camera_seat',np.array([-23.4*unit,0,4*unit+.02505]),Rotation.identity())]
# Native housing axes: X along camera width, Y up, Z out of the front plate.
# ROS camera_link axes: X forward, Y left, Z up (matching official Xacro).
ros_to_native=Rotation.from_matrix(np.array([[0,1,0],[0,0,1],[1,0,0]],float));optical_rpy=[-np.pi/2,0,-np.pi/2];reports=[]
for label,model,parent,t,rot in specs:
 assert root.find(f"link[@name='{parent}']") is not None
 prefix='realsense_'+label;housing=prefix+'_housing';link=ET.SubElement(root,'link',name=housing);v=ET.SubElement(link,'visual',name=housing+'_visual');ET.SubElement(v,'origin',xyz='0 0 0',rpy='0 0 0')
 d405=model=='d405';dims=np.array([.042,.042,.023]) if d405 else np.array([.090,.025,.02505]);mass=.060 if d405 else .075
 filename='../realsense/derived/d405_colored.obj' if d405 else '../realsense/meshes/d435.dae';mesh_scale=.001 if d405 else 1.
 ET.SubElement(ET.SubElement(v,'geometry'),'mesh',filename=filename,scale=' '.join(str(mesh_scale) for _ in range(3)))
 # Conservative housing box, with slightly rounded camera details handled by visuals.
 c=ET.SubElement(link,'collision',name=housing+'_collision');ET.SubElement(c,'origin',xyz=f'0 0 {-dims[2]/2:.12g}',rpy='0 0 0');ET.SubElement(ET.SubElement(c,'geometry'),'box',size=' '.join(str(x) for x in dims));inertial(link,mass,dims)
 fixed(root,prefix+'_mount_joint',parent,housing,t,rot.as_euler('xyz'))
 depth_x=.009 if d405 else .0175;front_offset=.0038 if d405 else .0043;cam_link=prefix+'_link';frame(root,cam_link,housing,[depth_x,0,-front_offset],[-np.pi/2,-np.pi/2,0])
 mount_offset=.01465 if d405 else .0149;frame(root,prefix+'_bottom_screw_frame',housing,[0,-dims[1]/2,-mount_offset],[-np.pi/2,-np.pi/2,0])
 for stream,offset in [('depth',0),('infra1',0),('infra2',-.018 if d405 else -.050),('color',0 if d405 else .015)]:
  name=prefix+'_'+stream+'_frame';frame(root,name,cam_link,[0,offset,0]);frame(root,prefix+'_'+stream+'_optical_frame',name,(0,0,0),optical_rpy)
 if not d405:
  for kind in ['accel','gyro']:
   name=prefix+'_'+kind+'_frame';frame(root,name,cam_link,[-.01174,-.00552,.0051]);frame(root,prefix+'_'+kind+'_optical_frame',name,(0,0,0),optical_rpy)
 pitch=20 if d405 else 45;clearance_diameter=(3.3 if d405 else 3.4)*s;per_hole=pitch*(s-1)/2
 reports.append({'camera':prefix,'model':model,'housing_link':housing,'mount_parent':parent,'mount_xyz_m':t.tolist(),'mount_rpy':rot.as_euler('xyz').tolist(),'nominal_dimensions_m':dims.tolist(),'camera_mesh_scale':mesh_scale,'camera_scaled_to_match_robot':False,'mass_kg':mass,'inertia_method':'uniform box approximation; official Xacro tensor marked unreliable not copied','nominal_rear_M3_pitch_mm':pitch,'scaled_bracket_pitch_mm':pitch*s,'per_hole_pitch_offset_mm':per_hole,'mount_hole_diameter_mm':clearance_diameter,'M3_clearance_margin_after_pitch_offset_mm':(clearance_diameter-3)/2-per_hole,'sensor_frames':'Official Xacro nominal extrinsics; not calibrated','image_depth_output_configured':False})
for n,b in before_links.items():assert ET.tostring(root.find(f"link[@name='{n}']"))==b,n
assert before_joints==[ET.tostring(j) for j in root.findall('joint') if not j.get('name').startswith('realsense_')]
ET.indent(root,space='  ');temp=P.with_suffix('.urdf.pending');ET.ElementTree(root).write(temp,encoding='utf-8',xml_declaration=True);temp.replace(P)
report={'urdf':str(P),'source_sha256':hashlib.sha256(source).hexdigest(),'result_sha256':sha(P),'cameras':reports,'all_preexisting_links_and_joints_unchanged':True,'camera_size_policy':'Keep official nominal size; account for 0.2587 percent larger bracket hole pitch using available M3 clearance.','fixed_camera_count':3,'upstream_commit':'7a87097c499e3b0b69518d54a8e7a9ac1924e87c','upstream_repository':'https://github.com/realsenseai/realsense-ros','isaac_public_asset_search':'No D405 or D435i entry found in searched official public sensor catalog; used vendor official meshes instead.'}
(O/'installation.json').write_text(json.dumps(report,indent=2));print('REALSENSE_CAMERAS_INSTALLED',report['result_sha256'],flush=True)
f=R/'analysis/robot_collision/optimization.json';d=json.loads(f.read_text());d['result_sha256']=sha(P);d['collision_parts_by_link']={l.get('name'):len(l.findall('collision')) for l in root.findall('link')};d['total_collision_parts']=sum(d['collision_parts_by_link'].values());d['realsense_installation_report']='../realsense_installation/installation.json';d['validation_pending']=True;f.write_text(json.dumps(d,indent=2))
