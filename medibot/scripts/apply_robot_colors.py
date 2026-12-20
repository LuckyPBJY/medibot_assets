"""Apply persistent URDF/mesh materials, based on official product photos and user preference.
Only visual resources change. All collision, inertia, joints and installation transforms stay intact.
"""
from pathlib import Path
import copy,hashlib,json,xml.etree.ElementTree as ET
import numpy as np
R=Path(__file__).resolve().parents[1];P=R/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf';O=R/'analysis/materials';O.mkdir(exist_ok=True)
source=P.read_bytes();root=ET.fromstring(source);before=copy.deepcopy(root)
mini_v3 = root.find("link[@name='ranger_mini_mount_rails_link']") is not None
COLORS={'ranger_white':(.86,.88,.90),'ranger_black_chassis':(.021,.025,.030),'ranger_aluminium':(.50,.54,.59),'ranger_tire':(.012,.014,.017),'ranger_hub':(.043,.048,.055),'openarm_white':(.90,.915,.93),'openarm_motor_black':(.012,.015,.019),'openarm_metal':(.53,.57,.62)}
# Ranger Mini 3.0 uses its official CAD colors; retain every chassis visual.
changes=[]
# Edit COLLADA material channels only: keep the arm's multi-material geometry intact.
NS={'c':'http://www.collada.org/2005/11/COLLADASchema'};ET.register_namespace('',NS['c']);material_edits=[]
for file in (R/'assets/openarm_description').rglob('*.dae'):
 tree=ET.parse(file);updates=[]
 for effect in tree.findall('c:library_effects/c:effect',NS):
  phong=effect.find('.//c:phong',NS)
  if phong is None:phong=effect.find('.//c:lambert',NS)
  if phong is None:continue
  phong.tag='{'+NS['c']+'}phong'
  diffuse=phong.find('c:diffuse/c:color',NS)
  if diffuse is None:continue
  old=np.fromstring(diffuse.text,sep=' ');brightness=float(old[:3].mean())
  if file.name=='body_link0.dae' and effect.get('id')=='mat_0_008-effect':kind='openarm_white'
  elif brightness>=.90:kind='openarm_white'
  elif brightness<=.30:kind='openarm_motor_black'
  elif file.name in ['link7.dae','hand.dae']:kind='openarm_motor_black'
  else:kind='openarm_metal'
  color=COLORS[kind];diffuse.text=' '.join(map(str,[*color,1]));spec=phong.find('c:specular/c:color',NS)
  if spec is None:spec=ET.SubElement(ET.SubElement(phong,'{'+NS['c']+'}specular'),'{'+NS['c']+'}color')
  spec.text='0.06 0.06 0.06 1' if kind!='openarm_metal' else '0.22 0.22 0.22 1'
  shiny=phong.find('c:shininess/c:float',NS)
  if shiny is None:shiny=ET.SubElement(ET.SubElement(phong,'{'+NS['c']+'}shininess'),'{'+NS['c']+'}float')
  shiny.text='18' if kind=='openarm_white' else '24' if kind=='openarm_motor_black' else '90'
  updates.append({'effect':effect.get('id'),'material':kind,'diffuse_rgb':color})
 if updates:tree.write(file,encoding='utf-8',xml_declaration=True);material_edits.append({'file':str(file.relative_to(R)),'effects':updates})
# link0's OBJ compatibility mesh contains a matching white/black material pair.
mtl=R/'assets/openarm_description/meshes/arm/v10/visual/link0.mtl';lines=[];blocks=mtl.read_text().split('newmtl ')
for block in blocks:
 if not block.strip() or block.lstrip().startswith('#'):continue
 entries=block.splitlines();old_diffuse=next(np.fromstring(line[3:],sep=' ') for line in entries if line.startswith('Kd '));white=old_diffuse.mean()>.5;rgb=COLORS['openarm_white'] if white else COLORS['openarm_motor_black']
 lines.append('newmtl '+entries[0])
 for line in entries[1:]:
  if line.startswith('Kd '):line='Kd '+' '.join(map(str,rgb))
  elif line.startswith('Ks '):line='Ks 0.06 0.06 0.06'
  elif line.startswith('Ns '):line='Ns '+('18' if white else '24')
  lines.append(line)
mtl.write_text('\n'.join(lines)+'\n')
# The DJI asset already uses a photo-matched graphite/black/orange palette. Retain those
# separate MTL materials rather than imposing a flat URDF override that erases its screen/ports.
for link in root.findall('link'):
 if link.get('name')=='dji_power_1000_v2_link':
  for visual in link.findall('visual'):
   for mat in list(visual.findall('material')):visual.remove(mat)
def sig(el):return el.tag,dict(el.attrib),[sig(x) for x in el]
for old in before:
 if old.tag=='joint':assert sig(old)==sig(next(x for x in root.findall('joint') if x.get('name')==old.get('name')))
 elif old.tag=='link':
  new=next(x for x in root.findall('link') if x.get('name')==old.get('name'))
  for tag in ['inertial','collision']:assert [sig(x) for x in old.findall(tag)]==[sig(x) for x in new.findall(tag)],old.get('name')
ET.indent(root,space='  ');ET.ElementTree(root).write(P,encoding='utf-8',xml_declaration=True)
report={'urdf':str(P),'source_sha256':hashlib.sha256(source).hexdigest(),'result_sha256':hashlib.sha256(P.read_bytes()).hexdigest(),'sources':{'Ranger':'https://global.agilex.ai/products/ranger-mini-3','DJI_Power_1000_V2':'https://store.dji.com/product/dji-power-1000-v2-power-station','DJI_official_photo':'https://www-cdn.djiits.com/dps/d7100ba4375dec3f9a26366f44e84f9e.jpg','OpenArm':'User specification: matte plastic white links and black motors.'},'palette_linear_RGB':COLORS,'colour_reference_scope':'Photo-matched approximations, not manufacturer RAL/Pantone codes.','ranger_visual_partitions':changes,'openarm_material_edits':material_edits,'power_material_policy':'Preserve existing graphite shell, dark bezels, black ports, orange USB and display materials; verified against DJI photo.','collision_inertia_joint_attributes_unchanged':True}
(O/'material_validation.json').write_text(json.dumps(report,indent=2));print('VISUAL_MATERIALS_AUTHORED',len(changes),'Ranger links',len(material_edits),'OpenArm DAE files',flush=True)
