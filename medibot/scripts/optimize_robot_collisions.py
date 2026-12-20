"""Build explicit convex compounds for dynamic robot links, preserving all non-collision data.
Run with coacd, fast-simplification and pycollada available on PYTHONPATH.
"""
from pathlib import Path
import copy,hashlib,json,os,concurrent.futures,xml.etree.ElementTree as ET
import numpy as np,trimesh
import coacd
R=Path(__file__).resolve().parents[1];P=R/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf';D=R/'assets/collision_optimized';O=R/'analysis/robot_collision';D.mkdir(exist_ok=True);O.mkdir(exist_ok=True)

def decompose(task):
 key,file,scale,kind=task;cache=D/(key+'.json')
 if cache.exists():return json.loads(cache.read_text())
 coacd.set_log_level('warn');raw=trimesh.load(file,force='scene' if str(file).endswith('.dae') else 'mesh',process=True)
 mesh=raw.to_geometry() if isinstance(raw,trimesh.Scene) else raw;mesh.vertices*=np.abs(scale);mesh.merge_vertices();mesh.remove_unreferenced_vertices();original_bounds=mesh.bounds.copy();original_faces=len(mesh.faces);original_vertices=mesh.vertices.copy()
 if kind=='wheel':
  # Tire and hub remain separate convex bodies, instead of a full-width cylinder across the tire.
  parts=mesh.split(only_watertight=False);results=[x.convex_hull for x in parts if len(x.faces)>8]
 else:
  limit=6000 if kind=='base' else 5000 if kind in ['finger','hand'] else 6000
  if len(mesh.faces)>limit:
   mesh=mesh.simplify_quadric_decimation(face_count=limit,aggression=5)
  centre=mesh.bounds.mean(0);mesh.vertices-=centre
  tolerance={'base':.004,'body':.002,'arm':.0015,'finger':.0007,'hand':.0009,'steering':.002}[kind]
  count={'base':40,'body':20,'arm':10,'finger':12,'hand':12,'steering':8}[kind]
  hulls=coacd.run_coacd(coacd.Mesh(np.asarray(mesh.vertices,dtype=np.float64),np.asarray(mesh.faces,dtype=np.int32)),threshold=tolerance,real_metric=True,max_convex_hull=count,preprocess_resolution=120 if kind=='base' else 140 if kind in ['finger','hand'] else 80,resolution=1500,mcts_nodes=12,mcts_iterations=70,mcts_max_depth=3,merge=True,decimate=True,max_ch_vertex=96,seed=11)
  results=[]
  for vertices,faces in hulls:
   vertices=np.asarray(vertices)+centre
   # Voxel preprocessing must not invent fingers longer than their actual visual envelope.
   if kind in ['finger','hand']:vertices=np.clip(vertices,original_bounds[0],original_bounds[1])
   part=trimesh.Trimesh(vertices=vertices,faces=faces,process=True).convex_hull
   if part.volume>1e-12:results.append(part)
 files=[];final_parts=[]
 for i,part in enumerate(results):
  # PhysX supports at most 255 convex vertices; wheel hulls are decimated only if necessary.
  if len(part.vertices)>240:
   part=part.simplify_quadric_decimation(face_count=180).convex_hull
  assert part.is_convex and part.is_watertight and len(part.vertices)<=255,(key,len(part.vertices))
  name=f'{key}_{i:02}.stl';part.export(D/name);files.append(name);final_parts.append(part)
 assert files,key
 results=final_parts
 all_vertices=np.vstack([p.vertices for p in results]);report={'key':key,'source':str(file),'kind':kind,'source_faces':original_faces,'convex_parts':files,'output_triangles':sum(len(p.faces) for p in results),'source_bounds_m':original_bounds.tolist(),'output_bounds_m':[all_vertices.min(0).tolist(),all_vertices.max(0).tolist()],'max_bbox_error_m':float(np.max(np.abs(np.array([all_vertices.min(0),all_vertices.max(0)])-original_bounds)))}
 cache.write_text(json.dumps(report,indent=2));print('COLLISION_DECOMPOSED',kind,key,len(files),report['output_triangles'],flush=True);return report

if __name__=='__main__':
 source=P.read_bytes();root=ET.fromstring(source);source_map=D/'source_collisions.json'
 if not source_map.exists():source_map.write_text(json.dumps({l.get('name'):[ET.tostring(c,encoding='unicode') for c in l.findall('collision')] for l in root.findall('link')},indent=2))
 original=json.loads(source_map.read_text());tasks={};mapping={}
 mini_v3 = root.find("link[@name='ranger_mini_mount_rails_link']") is not None
 for link in root.findall('link'):
  name=link.get('name');entries=[]
  if mini_v3 and (name=='base_link' or name.startswith('ranger_mini_') or name in ['fr_wheel_link','fl_wheel_link','rl_wheel_link','rr_wheel_link'] or 'steering' in name):
   mapping[name]=[{'original':ET.tostring(c,encoding='unicode')} for c in link.findall('collision')];continue
  if name.startswith('realsense_') or '_d405_' in name or name.startswith('openarm_head_') or (name=='openarm_body_link0' and root.find("link[@name='openarm_head_thickened_shell']") is not None):
   mapping[name]=[{'original':ET.tostring(c,encoding='unicode')} for c in link.findall('collision')];continue
  for text in original.get(name,[]):
   collision=ET.fromstring(text);mesh=collision.find('geometry/mesh')
   if mesh is None:entries.append({'original':text});continue
   filename=mesh.get('filename');kind='arm'
   if name=='base_link':kind='base'
   elif name.endswith('_wheel_link') and 'steering' not in name and not name.startswith('openarm_'):kind='wheel'
   elif 'steering' in name:kind='steering'
   elif name=='openarm_body_link0':kind='body'
   elif name.endswith('_hand'):
    kind='hand';filename=link.find('visual/geometry/mesh').get('filename')
    if filename.endswith('/hand_without_old_base.stl'):filename='../openarm_description/meshes/ee/openarm_hand/visual/hand.dae'
   elif 'finger' in name:kind='finger';filename=link.find('visual/geometry/mesh').get('filename')
   file=(P.parent/filename).resolve();scale=np.fromstring(mesh.get('scale','1 1 1'),sep=' ');key=kind+'_'+hashlib.sha256(file.read_bytes()+np.abs(scale).tobytes()).hexdigest()[:12];tasks[key]=(key,file,scale,kind);entries.append({'key':key,'scale_sign':np.sign(scale).tolist(),'origin':collision.find('origin').attrib if collision.find('origin') is not None else {'xyz':'0 0 0','rpy':'0 0 0'}})
  mapping[name]=entries
 reports={}
 with concurrent.futures.ProcessPoolExecutor(max_workers=4) as pool:
  futures={pool.submit(decompose,t):key for key,t in tasks.items()}
  for future in concurrent.futures.as_completed(futures):reports[futures[future]]=future.result()
 original_signatures={l.get('name'):{'visual':[ET.tostring(v) for v in l.findall('visual')],'inertial':[ET.tostring(v) for v in l.findall('inertial')]} for l in root.findall('link')};old_joints=[ET.tostring(j) for j in root.findall('joint')];counts={}
 for link in root.findall('link'):
  name=link.get('name')
  for c in list(link.findall('collision')):link.remove(c)
  for entry in mapping[name]:
   if 'original' in entry:link.append(ET.fromstring(entry['original']));continue
   for i,file in enumerate(reports[entry['key']]['convex_parts']):
    path=D/file;sign=np.array(entry['scale_sign'])
    if (sign<0).any():
     path=D/(path.stem+'_mirror_'+''.join('n' if x<0 else 'p' for x in sign)+'.stl')
     if not path.exists():
      part=trimesh.load(D/file,force='mesh');T=np.eye(4);T[:3,:3]=np.diag(sign);part.apply_transform(T);part.export(path)
    c=ET.SubElement(link,'collision',{'name':name+'_convex_'+str(i)});ET.SubElement(c,'origin',entry['origin']);ET.SubElement(ET.SubElement(c,'geometry'),'mesh',{'filename':os.path.relpath(path,P.parent),'scale':'1 1 1'})
  if name.startswith('openarm_') and name.endswith('_finger'):
   c=ET.SubElement(link,'collision',{'name':name+'_contact_pad'});ET.SubElement(c,'origin',{'xyz':'0 '+str(-.005 if name.endswith('_left_finger') else .005)+' 0.071','rpy':'0 0 0'});ET.SubElement(ET.SubElement(c,'geometry'),'box',{'size':'0.016 0.002 0.018'})
  counts[name]=len(link.findall('collision'));assert [ET.tostring(v) for v in link.findall('visual')]==original_signatures[name]['visual'];assert [ET.tostring(v) for v in link.findall('inertial')]==original_signatures[name]['inertial']
 assert old_joints==[ET.tostring(j) for j in root.findall('joint')]
 ET.indent(root,space='  ');temp=P.with_suffix('.urdf.pending');ET.ElementTree(root).write(temp,encoding='utf-8',xml_declaration=True);os.replace(temp,P)
 report={'urdf':str(P),'source_sha256':hashlib.sha256(source).hexdigest(),'result_sha256':hashlib.sha256(P.read_bytes()).hexdigest(),'visuals_inertials_joints_unchanged':True,'collision_parts_by_link':counts,'total_collision_parts':sum(counts.values()),'decomposition':reports,'all_collision_mesh_scales_positive_one':True,'finger_collision_source':'actual visual DAE geometry instead of oversized legacy finger STL','validation_pending':True}
 (O/'optimization.json').write_text(json.dumps(report,indent=2));print('ROBOT_COLLISION_COMPOUNDS_AUTHORED',sum(counts.values()),flush=True)
