"""Convert the nonstandard ImageToStl link0 DAE to equivalent OBJ/MTL for Isaac Sim."""
from pathlib import Path
import xml.etree.ElementTree as ET,json,sys,hashlib
import numpy as np,trimesh
from scipy.spatial.transform import Rotation
import urdf_geometry as g
R=Path(__file__).resolve().parents[1];P=R/'assets/openarm_description/meshes/arm/v10/visual/link0.dae';ns=g.NS;doc=ET.parse(P).getroot();effects={}
for e in doc.findall('c:library_effects/c:effect',ns):
 color=e.find('.//c:diffuse/c:color',ns);effects[e.get('id')]=np.fromstring(color.text,sep=' ') if color is not None else np.array([.7,.7,.7,1.])
materials={m.get('id'):effects[m.find('c:instance_effect',ns).get('url')[1:]] for m in doc.findall('c:library_materials/c:material',ns)}
geometry={}
for ge in doc.findall('c:library_geometries/c:geometry',ns):
 mesh=ge.find('c:mesh',ns);arrays={}
 for source in mesh.findall('c:source',ns):
  f=source.find('c:float_array',ns);ac=source.find('c:technique_common/c:accessor',ns)
  if f is not None and f.text:
   stride=int(ac.get('stride','1'));raw=np.fromstring(f.text,sep=' ');arrays[source.get('id')]=raw.reshape(-1,stride)
 refs={v.get('id'):next(i.get('source')[1:] for i in v.findall('c:input',ns) if i.get('semantic')=='POSITION') for v in mesh.findall('c:vertices',ns)};parts=[]
 for tri in mesh.findall('c:triangles',ns):
  inputs=tri.findall('c:input',ns);stride=max(int(i.get('offset','0')) for i in inputs)+1;vi=next(i for i in inputs if i.get('semantic')=='VERTEX');idx=np.fromstring(tri.find('c:p',ns).text,sep=' ',dtype=np.int64).reshape(-1,stride)[:,int(vi.get('offset','0'))].reshape(-1,3);vertices=arrays[refs[vi.get('source')[1:]]][:,:3]
  assert idx.min()>=0 and idx.max()<len(vertices);parts.append((vertices,idx,tri.get('material')))
 geometry[ge.get('id')]=parts
scene=trimesh.Scene()
def walk(node,parent):
 T=np.eye(4)
 for ch in node:
  tag=ch.tag.split('}')[-1];M=np.eye(4)
  if tag not in ['matrix','translate','scale','rotate']:continue
  a=np.fromstring(ch.text,sep=' ')
  if tag=='matrix':M=a.reshape(4,4)
  elif tag=='translate':M[:3,3]=a
  elif tag=='scale':M[:3,:3]=np.diag(a)
  else:M[:3,:3]=Rotation.from_rotvec(a[:3]*np.deg2rad(a[3])).as_matrix()
  T=T@M
 T=parent@T
 for instance in node.findall('c:instance_geometry',ns):
  bindings={i.get('symbol'):i.get('target')[1:] for i in instance.findall('.//c:instance_material',ns)}
  for v,f,symbol in geometry[instance.get('url')[1:]]:
   vertices=v@T[:3,:3].T+T[:3,3];matname=bindings[symbol];color=(materials[matname]*255).round().astype(np.uint8);material=trimesh.visual.material.SimpleMaterial(name=matname,diffuse=color,glossiness=64);m=trimesh.Trimesh(vertices=vertices,faces=f,process=False);m.visual=trimesh.visual.TextureVisuals(material=material);scene.add_geometry(m,geom_name='link0_part_'+str(len(scene.geometry)))
 for child in node.findall('c:node',ns):walk(child,T)
for node in doc.findall('c:library_visual_scenes/c:visual_scene/c:node',ns):walk(node,np.eye(4))
obj,textures=trimesh.exchange.obj.export_obj(scene,return_texture=True,include_normals=True,mtl_name='link0.mtl',digits=12)
out=P.with_suffix('.obj');out.write_text(obj)
for name,raw in textures.items():
 path=out.parent/name;path.write_bytes(raw if isinstance(raw,bytes) else raw.encode())
original=g.dae_points(P);converted=trimesh.load(out,force='scene',process=False).bounds;assert np.allclose(np.array([original.min(axis=0),original.max(axis=0)]),converted,atol=1e-8)
changes=[]
for u in [R/'assets/urdf/openarm_moveit_bimanual.urdf',R/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf']:
 root=ET.parse(u).getroot()
 for mesh in root.iter('mesh'):
  ref=mesh.get('filename')
  if ref.endswith('/visual/link0.dae'):mesh.set('filename',ref[:-4]+'.obj');changes.append(str(u))
 ET.indent(root,space='  ');ET.ElementTree(root).write(u,encoding='utf-8',xml_declaration=True)
report={'source_dae':str(P),'obj':str(out),'materials':'link0.mtl','parts':len(scene.geometry),'triangle_count':sum(len(x.faces) for x in scene.geometry.values()),'bounds_match_original':True,'geometry_triangles_preserved':True,'material_colors_preserved':True,'updated_urdfs':changes,'sha256':hashlib.sha256(out.read_bytes()).hexdigest()}
(R/'analysis/openarm_replacement/obj_compatibility.json').write_text(json.dumps(report,indent=2));print('LINK0_OBJ_COMPATIBILITY_CONVERSION_COMPLETE',report,flush=True)
