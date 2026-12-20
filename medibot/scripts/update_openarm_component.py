"""Rebuild the mobile robot's arm subtree exclusively from the local standalone URDF.
Preserves Ranger, power station and the current arm installation transform.
"""
from pathlib import Path
import copy,json,xml.etree.ElementTree as ET,hashlib
import urdf_geometry as geo
R=Path(__file__).resolve().parents[1];source=R/'assets/urdf/openarm_moveit_bimanual.urdf';target=R/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf';src=ET.parse(source).getroot();robot=ET.parse(target).getroot();mount=copy.deepcopy(robot.find("joint[@name='base_link_to_openarm_body_link0']"));assert mount is not None
geo.URDF=source;v=geo.measure(src);factor=.775/v['assembly_height_m'];scaled=geo.scaled(src,factor)
for p in list(robot):
 if p.tag=='link' and p.get('name','').startswith(('openarm_','realsense_')):robot.remove(p)
 elif p.tag=='joint' and (p.find('child').get('link').startswith(('openarm_','realsense_')) or p.find('parent').get('link').startswith(('openarm_','realsense_'))):robot.remove(p)
 elif p.tag=='ros2_control' and p.get('name','').startswith(('openarm_','realsense_')):robot.remove(p)
robot.append(mount)
for p in scaled:
 if p.tag=='link' and p.get('name') not in ['world','base_link']:robot.append(copy.deepcopy(p))
 elif p.tag=='joint' and p.find('parent').get('link')!='world':robot.append(copy.deepcopy(p))
ET.indent(robot,space='  ');ET.ElementTree(robot).write(target,encoding='utf-8',xml_declaration=True);geo.URDF=target;v=geo.measure(robot)
if robot.find("link[@name='ranger_mini_mount_rails_link']") is not None:
 ground=json.loads((R/'analysis/ranger_mini_v3_replacement/replacement.json').read_text())['base_link_height_above_ground_m']
 assert abs(v['visual']['bounds_in_base_link_m'][1][2]+ground-1.1)<1e-6
else:assert abs(v['visual']['height_m']-1.1)<1e-6
print('LOCAL_OPENARM_COMPONENT_UPDATED',factor,hashlib.sha256(target.read_bytes()).hexdigest())
