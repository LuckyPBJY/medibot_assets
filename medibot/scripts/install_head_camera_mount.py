"""Install the user's thickened rear half-shell, head bracket and locked 155deg seat.
Only the combined Medibot URDF is changed. Source STL coordinates are millimetres.
"""
from pathlib import Path
import json,hashlib,copy,concurrent.futures,xml.etree.ElementTree as ET,shutil
import numpy as np,trimesh,coacd
from scipy.spatial.transform import Rotation
R=Path(__file__).resolve().parents[1];P=R/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf';A=R/'assets/head_camera_mount';D=A/'derived';O=R/'analysis/head_camera_mount';SOURCE=Path('/media/fsh/Hao Zhao 赵豪/Music/openarm_standalone/final');BODY=R/'assets/openarm_description/meshes/body/v10/visual/body_link0.dae'
for p in [A,D,O]:p.mkdir(exist_ok=True,parents=True)

def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def build_convex(task):
 name,vertices,faces,cap,threshold=task;key=name+'_'+hashlib.sha256(vertices.tobytes()+faces.tobytes()).hexdigest()[:10];cache=D/(key+'.json')
 if cache.exists():return json.loads(cache.read_text())
 m=trimesh.Trimesh(vertices,faces,process=True);m.vertices*=.001;bounds=m.bounds.copy()
 if len(m.faces)>9000:m=m.simplify_quadric_decimation(face_count=9000,aggression=4)
 centre=m.bounds.mean(0);m.vertices-=centre;coacd.set_log_level('warn')
 result=coacd.run_coacd(coacd.Mesh(np.asarray(m.vertices,np.float64),np.asarray(m.faces,np.int32)),threshold=threshold,real_metric=True,max_convex_hull=cap,preprocess_resolution=120,resolution=1600,mcts_nodes=12,mcts_iterations=70,mcts_max_depth=3,merge=True,decimate=True,max_ch_vertex=96,seed=11)
 files=[]
 for i,(v,f) in enumerate(result):
  h=trimesh.Trimesh(np.clip(np.asarray(v)+centre,bounds[0],bounds[1]),f,process=True).convex_hull;assert h.is_convex and h.is_watertight and len(h.vertices)<=255
  file=key+f'_{i:02}.stl';h.export(D/file);files.append(file)
 report={'kind':name,'native_metre_hulls':files,'source_bounds_m':bounds.tolist()};cache.write_text(json.dumps(report,indent=2));print('HEAD_CONVEX_BUILT',name,len(files),flush=True);return report

def export_visual(mesh,file,color):
 m=mesh.copy();m.visual=trimesh.visual.TextureVisuals(material=trimesh.visual.material.SimpleMaterial(name='head_'+file,diffuse=np.round(np.r_[color,1]*255).astype(np.uint8),glossiness=8))
 obj,mtl=trimesh.exchange.obj.export_obj(m,return_texture=True,include_normals=True,mtl_name=file+'.mtl',digits=12);(D/(file+'.obj')).write_text(obj)
 for n,b in mtl.items():(D/n).write_bytes(b if isinstance(b,bytes) else b.encode())

def inertial(link,mass,centre,I):
 i=ET.SubElement(link,'inertial');ET.SubElement(i,'origin',xyz=' '.join(f'{x:.12g}' for x in centre),rpy='0 0 0');ET.SubElement(i,'mass',value=f'{mass:.12g}');ET.SubElement(i,'inertia',**{n:f'{I[a,b]:.12g}' for n,a,b in [('ixx',0,0),('iyy',1,1),('izz',2,2),('ixy',0,1),('ixz',0,2),('iyz',1,2)]})

def collision_mesh(link,file,unit,name):
 m=trimesh.load(D/file,force='mesh');m.vertices*=unit/.001;m=trimesh.convex.convex_hull(m.vertices.astype(np.float32).astype(np.float64));target=Path(file).stem+'_robot.stl';m.export(D/target);c=ET.SubElement(link,'collision',name=name);ET.SubElement(c,'origin',xyz='0 0 0',rpy='0 0 0');ET.SubElement(ET.SubElement(c,'geometry'),'mesh',filename='../head_camera_mount/derived/'+target,scale='1 1 1')

def collision_box(link,name,centre,extent,unit):
 c=ET.SubElement(link,'collision',name=name);ET.SubElement(c,'origin',xyz=' '.join(f'{v:.12g}' for v in np.array(centre)*unit),rpy='0 0 0');ET.SubElement(ET.SubElement(c,'geometry'),'box',size=' '.join(f'{v:.12g}' for v in np.array(extent)*unit))

def loft(x0,y0,x1,y1,z0,z1):
 points=np.array([[-23.4+x*xr/2,y*yr/2,z] for xr,yr,z in [(x0,y0,z0),(x1,y1,z1)] for x in [-1,1] for y in [-1,1]])
 return trimesh.convex.convex_hull(points)

if __name__=='__main__':
 provenance=[]
 for file in ['openarm_body_thickened.stl','bracket_main.stl','bracket_camera_seat.stl']:
  source=SOURCE/file
  if source.exists():shutil.copy2(source,A/file);assert digest(source)==digest(A/file)
  else:assert (A/file).exists(),file
  provenance.append({'source':str(source),'local':str(A/file),'sha256':digest(A/file)})
 scene=trimesh.load(BODY,force='scene');rest_scene=trimesh.Scene();selected=None;head=[];structural=[];minor=[]
 for k,(name,raw) in enumerate(scene.geometry.items()):
  m=raw.copy();m.merge_vertices(merge_norm=True,merge_tex=True);kept=[]
  for part in m.split(only_watertight=False):
   if np.allclose(part.bounds,[[-84.7501373291,-79.9998931885,613],[.25,79.9998931885,773]],atol=.002) and part.is_watertight:
    assert selected is None;selected=part;continue
   kept.append(part)
   if part.bounds[0,2]>600:head.append(part)
   elif part.is_watertight and part.volume>2000:structural.append(part)
   else:minor.append(part)
  if kept:
   all_kept=trimesh.util.concatenate(kept);color=raw.visual.material.baseColorFactor
   all_kept.visual=trimesh.visual.TextureVisuals(material=trimesh.visual.material.SimpleMaterial(name='body_retained_'+str(k),diffuse=color,glossiness=8));rest_scene.add_geometry(all_kept,geom_name='retained_'+str(k))
 assert selected is not None and len(selected.faces)==30528
 obj,textures=trimesh.exchange.obj.export_obj(rest_scene,return_texture=True,include_normals=True,mtl_name='body_retained.mtl',digits=12);(D/'body_retained.obj').write_text(obj)
 for n,b in textures.items():(D/n).write_bytes(b if isinstance(b,bytes) else b.encode())
 replacement=trimesh.load(A/'openarm_body_thickened.stl',force='mesh');main=trimesh.load(A/'bracket_main.stl',force='mesh');seat=trimesh.load(A/'bracket_camera_seat.stl',force='mesh')
 for mesh,file,color in [(replacement,'thickened_shell',[.90,.915,.93]),(main,'bracket_main',[.90,.915,.93]),(seat,'camera_seat',[.055,.065,.075])]:export_visual(mesh,file,np.array(color))
 # Rebuild only the fixed body/root collision and new head accessories.
 tasks=[];tasks.append(('thickened_shell',replacement.vertices,replacement.faces,22,.0006))
 upper=main.submesh([np.flatnonzero(np.all(main.triangles[:,:,2]>=1128-.0001,axis=1))],append=True);tasks.append(('upper_bracket',upper.vertices,upper.faces,14,.0006))
 simple=[]
 reports={}
 with concurrent.futures.ProcessPoolExecutor(max_workers=4) as pool:
  for report in pool.map(build_convex,tasks):reports[report['kind']]=report
 source=P.read_bytes();root=ET.fromstring(source);baseline=O/'original_body_component.json'
 if not baseline.exists():baseline.write_text(json.dumps({'body_xml':ET.tostring(root.find("link[@name='openarm_body_link0']"),encoding='unicode'),'source_sha256':hashlib.sha256(source).hexdigest()},indent=2))
 old_links={l.get('name'):ET.tostring(l) for l in root.findall('link') if l.get('name')!='openarm_body_link0' and not l.get('name').startswith('openarm_head_')};old_joints=[ET.tostring(j) for j in root.findall('joint') if not j.get('name').startswith('openarm_head_')]
 for element in list(root):
  if element.tag in ['link','joint'] and element.get('name','').startswith('openarm_head_'):root.remove(element)
 body=root.find("link[@name='openarm_body_link0']");visual=body.find('visual');unit=float(visual.find('geometry/mesh').get('scale').split()[0]);assert abs(unit-.00100258732212)<1e-10
 visual.find('geometry/mesh').set('filename','../head_camera_mount/derived/body_retained.obj')
 original_body=ET.fromstring(json.loads(baseline.read_text())['body_xml'])
 for c in list(body.findall('collision')):body.remove(c)
 for c in original_body.findall('collision'):body.append(copy.deepcopy(c))
 # The source body already includes the original half-shell mass. Add its material increment only.
 delta_mass=(replacement.volume-selected.volume)*unit**3*1240;assert delta_mass>0
 for name,mesh,visual_file in [('openarm_head_thickened_shell',replacement,'thickened_shell.obj'),('openarm_head_camera_bracket',main,'bracket_main.obj'),('openarm_head_camera_seat',seat,'camera_seat.obj')]:
  link=ET.SubElement(root,'link',name=name);v=ET.SubElement(link,'visual',name=name+'_visual');ET.SubElement(v,'origin',xyz='0 0 0',rpy='0 0 0');ET.SubElement(ET.SubElement(v,'geometry'),'mesh',filename='../head_camera_mount/derived/'+visual_file,scale=' '.join(f'{unit:.12g}' for _ in range(3)))
  physical=mesh.copy();physical.vertices*=unit;physical.density=1240
  if name.endswith('thickened_shell'):
   # Incremental mass accounting avoids counting the old shell twice.
   mass=delta_mass
   J=lambda x:np.dot(x,x)*np.eye(3)-np.outer(x,x)
   dv=replacement.volume-selected.volume;centre_mm=(replacement.volume*replacement.center_mass-selected.volume*selected.center_mass)/dv
   delta_I_mm5=replacement.moment_inertia+replacement.volume*J(replacement.center_mass)-selected.moment_inertia-selected.volume*J(selected.center_mass)-dv*J(centre_mm)
   I=delta_I_mm5*unit**5*1240;assert np.linalg.eigvalsh(I).min()>0;inertial(link,mass,centre_mm*unit,I)
   for i,f in enumerate(reports['thickened_shell']['native_metre_hulls']):collision_mesh(link,f,unit,name+'_convex_'+str(i))
  else:
   inertial(link,physical.mass,physical.center_mass,physical.moment_inertia)
   if name.endswith('bracket'):
    collision_box(link,name+'_platform',[-23.4,0,780.5],[46,80,5],unit)
    for i,h in enumerate([loft(46,80,62,30,783,808),loft(62,30,30,48,1108,1128)]):
     file='bracket_loft_'+str(i)+'.stl';h.vertices*=.001;h.export(D/file);collision_mesh(link,file,unit,name+'_loft_'+str(i))
    for label,centre,dims in [('web',[-23.4,0,958],[50,6,300]),('flange_left',[-51.4,0,958],[6,30,300]),('flange_right',[4.6,0,958],[6,30,300])]:collision_box(link,name+'_'+label,centre,dims,unit)
    for i,f in enumerate(reports['upper_bracket']['native_metre_hulls']):collision_mesh(link,f,unit,name+'_upper_'+str(i))
   else:
    collision_box(link,name+'_plate',[-23.4,0,2],[90,32,4],unit)
    for i,x in enumerate([-40.4,-6.4]):collision_box(link,name+'_ear_'+str(i),[x,0,-12],[6,16,24],unit)
 # Measured STL top is 777.89001465 mm, rather than the generator's rounded 778 mm.
 dz=float(replacement.bounds[1,2]-778);angle=155.;rot=Rotation.from_euler('xyz',[angle,0,90],degrees=True);seat_translation=Rotation.from_euler('z',90,degrees=True).apply(np.array([23.4,0,0])+Rotation.from_euler('x',angle,degrees=True).apply([0,0,14]))+np.array([16.6,0,1154])
 joints=[('openarm_head_shell_joint','openarm_body_link0','openarm_head_thickened_shell',[0,0,0],[0,0,0]),('openarm_head_bracket_joint','openarm_body_link0','openarm_head_camera_bracket',[0,0,dz],[0,0,0]),('openarm_head_camera_seat_joint','openarm_head_camera_bracket','openarm_head_camera_seat',seat_translation,[np.deg2rad(angle),0,np.pi/2])]
 for name,parent,child,xyz,rpy in joints:
  j=ET.SubElement(root,'joint',name=name,type='fixed');ET.SubElement(j,'parent',link=parent);ET.SubElement(j,'child',link=child);ET.SubElement(j,'origin',xyz=' '.join(f'{v:.12g}' for v in np.array(xyz)*unit),rpy=' '.join(f'{v:.12g}' for v in rpy))
 assert old_joints==[ET.tostring(j) for j in root.findall('joint') if not j.get('name').startswith('openarm_head_')]
 for name,data in old_links.items():assert ET.tostring(root.find(f"link[@name='{name}']"))==data,name
 ET.indent(root,space='  ');temp=P.with_suffix('.urdf.pending');ET.ElementTree(root).write(temp,encoding='utf-8',xml_declaration=True);temp.replace(P)
 report={'urdf':str(P),'source_sha256':hashlib.sha256(source).hexdigest(),'result_sha256':digest(P),'source_files':provenance,'only_combined_urdf_changed':True,'removed_half_shell_bounds_mm':selected.bounds.tolist(),'removed_half_shell_faces':len(selected.faces),'retained_body_visual_faces':sum(len(m.faces) for m in rest_scene.geometry.values()),'body_other_visual_components_retained':True,'arms_base_power_wrist_mounts_and_existing_joints_unchanged':True,'mesh_unit_scale':unit,'bracket_base_flush_shift_mm':dz,'seat_tilt_degrees':angle,'seat_to_bracket_translation_native_mm':seat_translation.tolist(),'seat_to_bracket_rpy_radians':[np.deg2rad(angle),0,np.pi/2],'hinge_centre_native_mm':[16.6,0,1154],'density_kg_m3':1240,'density_is_estimate':True,'shell_added_mass_kg':delta_mass,'bracket_mass_kg':main.volume*unit**3*1240,'seat_mass_kg':seat.volume*unit**3*1240,'body_collision_policy':'Original fixed body compound retained; supplemental convex geometry covers the new thickened shell and new brackets','collision_decomposition':reports,'body_simple_convex_parts':len(simple)}
 (O/'installation.json').write_text(json.dumps(report,indent=2));print('HEAD_CAMERA_INSTALLED',report['result_sha256'],angle,flush=True)
 f=R/'analysis/robot_collision/optimization.json';d=json.loads(f.read_text());d['result_sha256']=digest(P);d['collision_parts_by_link']={l.get('name'):len(l.findall('collision')) for l in root.findall('link')};d['total_collision_parts']=sum(d['collision_parts_by_link'].values());d['head_camera_installation_report']='../head_camera_mount/installation.json';d['visuals_inertials_joints_unchanged']=False;d['non_collision_changes']='Requested head half-shell replacement and three fixed accessory links; all pre-existing joints, arms, base and power unchanged';d['validation_pending']=True;f.write_text(json.dumps(d,indent=2))
