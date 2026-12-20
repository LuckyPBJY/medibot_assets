"""Install official OpenArm v1 wrist-camera base replacement and D405 brackets.
The hand CAD already contains the old base: remove that visual component, retain
its existing inertial/collision contribution, and add only the base's extra tab.
No camera sensor/body is fabricated by this installer.
"""
from pathlib import Path
import copy,hashlib,json,xml.etree.ElementTree as ET
import numpy as np,trimesh,coacd
R=Path(__file__).resolve().parents[1];A=R/'assets/openarm_d405_wrist_mount';D=A/'derived';O=R/'analysis/d405_mount';D.mkdir(exist_ok=True);O.mkdir(exist_ok=True)
HAND=R/'assets/openarm_description/meshes/ee/openarm_hand/visual/hand.dae'
scene=trimesh.load(HAND,force='scene');retained=[];removed=[]
for geometry in scene.geometry.values():
 m=geometry.copy();m.merge_vertices(merge_norm=True,merge_tex=True)
 for part in m.split(only_watertight=False):
  if part.is_watertight and part.extents[1]>160 and part.extents[0]>50:removed.append(part)
  else:retained.append(part)
assert len(removed)==1
old=removed[0];assert len(old.faces)==9832 and np.allclose(old.bounds,[[ -28.49900055,-84.0579834,653.00061035],[28.50099945,84.0579834,679.00061035]],atol=.002)
trimesh.util.concatenate(retained).export(D/'hand_without_old_base.stl')
base=trimesh.load(A/'wrist-camera_base.stl',force='mesh');bracket=trimesh.load(A/'wrist-camera_D405.stl',force='mesh')
# Align the shared mounting ring and symmetric rail with the existing hand CAD.
# Native hand CAD is in millimetres: old base spans z=653.00061..679.00061.
rot=trimesh.transformations.rotation_matrix(np.pi/2,[0,0,1]);translation=np.array([.001,0,653.0006103515625])
base_hand=base.copy();base_hand.apply_transform(rot);base_hand.apply_translation(translation)
delta_volume=base.volume-old.volume;assert delta_volume>0
# Common mounting geometry correspondence (ring, rail wings, terminal ears).
from scipy.spatial import cKDTree
source_tree=cKDTree(old.vertices);dist,_=source_tree.query(base_hand.vertices);match=float(np.mean(dist<.05));assert match>.60
cache=D/'bracket_convex_native.json'
if not cache.exists():
 mesh=bracket.copy();mesh.vertices*=.001;centre=mesh.bounds.mean(0);mesh.vertices-=centre;coacd.set_log_level('warn')
 result=coacd.run_coacd(coacd.Mesh(mesh.vertices,mesh.faces.astype(np.int32)),threshold=.0006,real_metric=True,max_convex_hull=18,preprocess_resolution=100,resolution=1500,mcts_nodes=12,mcts_iterations=70,mcts_max_depth=3,merge=True,decimate=True,max_ch_vertex=96,seed=11)
 files=[]
 for i,(v,f) in enumerate(result):
  m=trimesh.Trimesh(np.asarray(v)+centre,f,process=True).convex_hull;assert m.is_watertight and m.is_convex and len(m.vertices)<=255
  file=f'bracket_native_convex_{i:02}.stl';m.export(D/file);files.append(file)
 cache.write_text(json.dumps({'files':files},indent=2))
parts=[trimesh.load(D/f,force='mesh') for f in json.loads(cache.read_text())['files']]

def inertial(link,mass,com,inertia):
 i=ET.SubElement(link,'inertial');ET.SubElement(i,'origin',xyz=' '.join(f'{v:.12g}' for v in com),rpy='0 0 0');ET.SubElement(i,'mass',value=f'{mass:.12g}');ET.SubElement(i,'inertia',**{k:f'{inertia[a,b]:.12g}' for k,a,b in [('ixx',0,0),('iyy',1,1),('izz',2,2),('ixy',0,1),('ixz',0,2),('iyz',1,2)]})

def install(path):
 data=path.read_bytes();root=ET.fromstring(data);old_joints=[ET.tostring(j) for j in root.findall('joint') if '_d405_' not in j.get('name')]
 for el in list(root):
  if '_d405_mount_' in el.get('name','') and el.tag in ['link','joint']:root.remove(el)
 factor=None;details=[]
 for side in ['left','right']:
  hand=root.find(f"link[@name='openarm_{side}_hand']");visual=hand.find('visual');origin=visual.find('origin');scale=np.fromstring(visual.find('geometry/mesh').get('scale'),sep=' ');assert np.allclose(scale,scale[0]);unit=scale[0];factor=unit/.001
  # New visual excludes only the old closed structural base; rail and fasteners remain.
  visual.find('geometry/mesh').set('filename','../openarm_d405_wrist_mount/derived/hand_without_old_base.stl')
  material=visual.find('material')
  if material is not None:visual.remove(material)
  material=ET.SubElement(visual,'material',name='openarm_hand_black');ET.SubElement(material,'color',rgba='0.012 0.015 0.019 1')
  base_name=f'openarm_{side}_d405_mount_base';bracket_name=f'openarm_{side}_d405_mount_bracket';T=np.fromstring(origin.get('xyz'),sep=' ')+translation*unit
  for name,file in [(base_name,'wrist-camera_base.stl'),(bracket_name,'wrist-camera_D405.stl')]:
   link=ET.SubElement(root,'link',name=name);v=ET.SubElement(link,'visual',name=name+'_visual');ET.SubElement(v,'origin',xyz='0 0 0',rpy='0 0 0');ET.SubElement(ET.SubElement(v,'geometry'),'mesh',filename='../openarm_d405_wrist_mount/'+file,scale=' '.join(f'{unit:.12g}' for _ in range(3)));mat=ET.SubElement(v,'material',name='d405_mount_black');ET.SubElement(mat,'color',rgba='0.025 0.028 0.032 1')
   if name==base_name:
    # Existing hand mass already includes the original base. Add the extra tab only.
    mass=delta_volume*unit**3*1240;centre=np.array([0,-37,1.5])*unit;dims=np.array([28,23.5,3])*unit;I=np.diag(mass/12*np.array([dims[1]**2+dims[2]**2,dims[0]**2+dims[2]**2,dims[0]**2+dims[1]**2]));inertial(link,mass,centre,I)
    c=ET.SubElement(link,'collision',name=name+'_extra_tab');ET.SubElement(c,'origin',xyz=' '.join(f'{x:.12g}' for x in np.array([0,-36.75,1.5])*unit),rpy='0 0 0');ET.SubElement(ET.SubElement(c,'geometry'),'box',size=' '.join(f'{x:.12g}' for x in dims))
   else:
    m=bracket.copy();m.vertices*=unit;m.density=1240;inertial(link,m.mass,m.center_mass,m.moment_inertia)
    for i,part in enumerate(parts):
     m=part.copy();m.vertices*=factor;file=f'bracket_{factor:.12g}_convex_{i:02}.stl';m.export(D/file);c=ET.SubElement(link,'collision',name=name+'_convex_'+str(i));ET.SubElement(c,'origin',xyz='0 0 0',rpy='0 0 0');ET.SubElement(ET.SubElement(c,'geometry'),'mesh',filename='../openarm_d405_wrist_mount/derived/'+file,scale='1 1 1')
  for name,parent,child,xyz,rpy in [(base_name+'_joint',hand.get('name'),base_name,T,[0,0,np.pi/2]),(bracket_name+'_joint',base_name,bracket_name,[0,0,0],[0,0,0])]:
   j=ET.SubElement(root,'joint',name=name,type='fixed');ET.SubElement(j,'parent',link=parent);ET.SubElement(j,'child',link=child);ET.SubElement(j,'origin',xyz=' '.join(f'{x:.12g}' for x in xyz),rpy=' '.join(f'{x:.12g}' for x in rpy))
  details.append({'side':side,'parent':hand.get('name'),'base_joint_xyz_m':T.tolist(),'base_joint_rpy':[0,0,np.pi/2],'mesh_unit_scale':unit,'base_mass_is_incremental_over_existing_hand':True,'added_mass_kg':float(delta_volume*unit**3*1240+bracket.volume*unit**3*1240)})
 assert old_joints==[ET.tostring(j) for j in root.findall('joint') if '_d405_' not in j.get('name')]
 ET.indent(root,space='  ');ET.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)
 return {'urdf':str(path),'source_sha256':hashlib.sha256(data).hexdigest(),'result_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'mounts':details,'links':len(root.findall('link')),'joints':len(root.findall('joint'))}
results=[install(R/'assets/urdf'/name) for name in ['openarm_moveit_bimanual.urdf','medibot_ranger_openarm_scaled_075.urdf']]
report={'source':'Official OpenArm hardware 1.1.0 Attachments','base_replacement_alignment_native_hand_mm':{'translation':translation.tolist(),'rotation_rpy':[0,0,np.pi/2],'old_base_matching_vertices_within_0_05_mm':match},'removed_old_base_visual_triangles':len(old.faces),'remaining_hand_visual_triangles':sum(len(x.faces) for x in retained),'base_additional_volume_mm3':delta_volume,'material_density_kg_m3':1240,'density_is_estimate':True,'bracket_convex_pieces':len(parts),'camera_body_or_sensor_added':False,'urdfs':results}
(O/'installation.json').write_text(json.dumps(report,indent=2));print('D405_MOUNTS_INSTALLED',json.dumps(report),flush=True)
# Refresh collision report's identity and inventory without changing earlier evidence.
f=R/'analysis/robot_collision/optimization.json';d=json.loads(f.read_text());d['result_sha256']=results[-1]['result_sha256'];r=ET.parse(results[-1]['urdf']).getroot();d['collision_parts_by_link']={l.get('name'):len(l.findall('collision')) for l in r.findall('link')};d['total_collision_parts']=sum(d['collision_parts_by_link'].values());d['d405_mount_installation_report']='../d405_mount/installation.json';d['validation_pending']=True;f.write_text(json.dumps(d,indent=2))
