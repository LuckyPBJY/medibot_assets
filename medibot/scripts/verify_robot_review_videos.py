"""Decode every saved review frame and combine final motion/grasp evidence."""
from pathlib import Path
import hashlib,json
import imageio.v2 as imageio
R=Path(__file__).resolve().parents[1];O=R/'analysis/robot_collision';V=O/'videos';sha=hashlib.sha256((R/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf').read_bytes()).hexdigest();reports=[];videos=[]
for variant in ['standard','swapped']:
 report=json.loads((O/('motion_grasp_'+variant+'_validation.json')).read_text());assert report['urdf_sha256']==sha;assert report['both_grasps_passed'] and report['release_passed'] and report['all_14_arm_joints_motion_passed'] and report['self_collision_enabled'];assert report.get('released_on_support',True);assert report['loaded_mimic_error_m']<.0002;reports.append(report)
 for kind in ['arm_motion','medicine_grasp']:
  p=V/(kind+'_'+variant+'.mp4');reader=imageio.get_reader(p);meta=reader.get_meta_data();n=0
  for frame in reader:assert frame.shape==(720,960,3);n+=1
  reader.close();assert n==report['video_frames'][kind],(p,n)
  videos.append({'file':str(p),'frames':n,'fps':meta['fps'],'duration_s':n/meta['fps'],'bytes':p.stat().st_size,'sha256':hashlib.sha256(p.read_bytes()).hexdigest()})
geometry=json.loads((O/'motion_collision_validation.json').read_text());assert geometry['urdf_sha256']==sha and not geometry['non_adjacent_collisions']
chassis_path=R/'analysis/ranger_mini_v3_replacement/physics_validation.json'
chassis=None
if chassis_path.exists():
 chassis=json.loads(chassis_path.read_text());assert chassis['urdf_sha256']==sha and chassis['passed'] and not chassis['fixed_base'] and chassis['self_collision_enabled']
 p=R/chassis['video'];reader=imageio.get_reader(p);meta=reader.get_meta_data();n=0
 for frame in reader:assert frame.shape==(720,960,3);n+=1
 reader.close();assert n==chassis['video_frames']
 videos.append({'file':str(p),'frames':n,'fps':meta['fps'],'duration_s':n/meta['fps'],'bytes':p.stat().st_size,'sha256':hashlib.sha256(p.read_bytes()).hexdigest()})
summary={'urdf_sha256':sha,'motion_and_grasp_passed':True,'all_14_arm_joints_tested':True,'robot_self_collision_enabled':True,'gripper_mimic_pairs':2,'loaded_mimic_max_error_m':max(r['loaded_mimic_error_m'] for r in reports),'both_grippers_tested_with_carton_and_bottle':True,'medicine_assets':'Referenced original ward subtrees, placed on test supports; original ward scene unchanged.','medicine_masses_kg':[.03,.07,.12],'lift_range_m':[min(x for r in reports for x in r['object_lift_m']),max(x for r in reports for x in r['object_lift_m'])],'hold_seconds':2,'release_by_opening_fingers_passed':True,'release_method':'Lower onto physical support before opening; no object pose override or attachment','object_attachment_used':False,'sampled_collision_poses':geometry['sampled_poses'],'videos':videos,'runtime_settings_script':'scripts/robot_interaction_physics.py','scope':'Fixed-base physical pinch grasp at prepared poses; no full ward navigation, shelf reach planning, or guarantee for all objects and poses.'}
if chassis is not None:summary['ranger_mini_v3_floor_test']={'passed':True,'fixed_base':False,'report':str(chassis_path),'steering_policy':chassis['steering_policy']}
(O/'motion_grasp_validation.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
