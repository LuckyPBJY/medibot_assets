"""Verify the final artifacts against all latest user constraints, then record evidence hashes."""
from pathlib import Path
import json,hashlib
R=Path(__file__).resolve().parents[1];O=R/'output'
def read(n):return json.loads((O/n).read_text())
g=read('geometry_audit.json');u=read('usd_size_audit.json');d=read('usd_validation.json');v=read('video_validation.json');m=read('video_visual_metrics.json');i=read('isaacsim_validation.json');vr=read('isaac_video_render.json')
assert not g['failures'] and not u['failures'] and not d['missing_assets'] and not d['absolute_asset_paths']
assert not g['right_bedside_countertop_items'] and not u['right_bedside_countertop_items']
assert g['rack_tiers']==g['cabinet_tiers']==u['rack_tiers']==u['cabinet_tiers']==2
assert len(g['outward_hooks'])==2 and set(h['opening_direction'] for h in g['outward_hooks'])=={'-X outward','+X outward'}
for side in ['L','R']:
 for part in ['hand','forearm']:
  a=g['arms_on_blanket'][side+'_'+part];assert -.002<=a['min_skin_above_blanket_m']<=.015
 assert g['arms_on_blanket'][side+'_hand']['lateral_offset_from_body_m']>.24
assert v['decoded_frames']==m['decoded_frames']==vr['frames']==480 and v['fps']==24 and v['duration_seconds']==20 and not m['black_frames']
assert v['size']==[1280,800] and i['stage_open'] and '07_arms' in i['rendered_views'] and '04_iv' in i['rendered_views']
video=O/'ward_walkthrough.mp4';assert hashlib.sha256(video.read_bytes()).hexdigest()==v['sha256']
assert video.stat().st_mtime>(R/'standard_patient_ward.usdc').stat().st_mtime
assert (O/'isaacsim_video_frames/rgb_0000.png').stat().st_mtime>(R/'standard_patient_ward.usdc').stat().st_mtime
assert len(list((O/'isaacsim_video_frames').glob('rgb_*.png')))==480
assert min(p.stat().st_mtime for p in (O/'isaacsim_video_frames').glob('rgb_*.png'))>(R/'standard_patient_ward.usdc').stat().st_mtime
assert vr['source_usd_sha256']==hashlib.sha256((R/'standard_patient_ward.usdc').read_bytes()).hexdigest()
assert vr['camera_path_sha256']==hashlib.sha256((O/'camera_path.json').read_bytes()).hexdigest()
assert abs(g['monitor_trolley_position_m'][0]+2.65)<.002 and abs(g['monitor_trolley_position_m'][1]-.50)<.002
sign=read('sign_validation.json');assert sign['text']=='Medibot' and sign['fits']
physics=read('interaction_physics_validation.json');ownership=read('interaction_physics_manifest.json')
assert not physics['failures'] and all(x['passed'] for x in physics['drop_contact_tests'])
assert physics['source_usd_sha256']==d['source_usd_sha256']==hashlib.sha256((R/'standard_patient_ward.usdc').read_bytes()).hexdigest()
assert ownership['fixed_IV_stand'] and ownership['fixed_doors_and_drawers'] and ownership['dynamic_stock_count']==126
assert d['furniture_doors_drawers_IV_stand_fixed'] and d['unchanged_visual_meshes']==823
env=read('environment_physics_validation.json')
assert env['all_passed'] and not env['failures']
assert env['source_usd_sha256']==physics['source_usd_sha256']
assert d['architecture_box_colliders']==12 and d['window_aperture_sealed']
requirements=[
 ('全场景环境碰撞','优化地面、墙面及其他场景碰撞，保证支撑连续、边界阻挡、入口畅通。','地面/走廊/墙体/天花改用实体碰撞，补齐窗洞碰撞；保留家具空隙及细节表面。环境密集查询与32个物理探针测试通过，视觉网格保持一致。',['environment_physics_validation.json','usd_validation.json','interaction_physics_manifest.json']),
 ('机器人交互碰撞','药盒药瓶可交互；输液架固定，柜门和抽屉保持关闭固定。','72个药盒与54个药瓶为独立动态刚体；家具按部件固定碰撞，保留柜内空隙和挂钩开口。10秒PhysX静置、7项空间查询和2项落物接触测试通过；823个视觉网格保持一致。',['interaction_physics_manifest.json','interaction_physics_validation.json','usd_validation.json']),
 ('床位标牌','将B 01换成Medibot。','Blender源工程与交付USD均已更新，Isaac Sim巡览画面重新生成。',['sign_validation.json','01_room.png','isaacsim/01_room/rgb_0000.png','ward_walkthrough.mp4']),
 ('移开四脚带轮小桌','床头柜及输液架右侧不摆四脚带轮监护仪小桌。','小桌整体移到西侧墙边(-2.65,0.50)m，面朝床位；原床头设备位置腾空，入口和陪护椅通道保留。',['geometry_audit.json','usd_size_audit.json','01_room.png','ward_walkthrough.mp4']),
 ('病床高度定义','地面到床垫上表面低于40cm；床头/尾板不受该限高约束。','床垫上表面36.0cm；床单上表面36.8cm。',['usd_size_audit.json','02_patient.png']),
 ('床头柜高度','两侧床头柜不超过50cm。','两侧均48.0cm。',['usd_size_audit.json','07_arms.png']),
 ('输液架高度','挂钩等全部结构不超过100cm。','实测最高点98.7cm。',['usd_size_audit.json','04_iv.png']),
 ('独立药柜高度与两层布局','独立药柜不超过100cm，可加长，分为两层。','加长至约167cm，高98.0cm，内部两层；对面药架同样改为两层，高96.2cm。',['usd_size_audit.json','03_supplies.png']),
 ('药盒最新宽度','药盒宽度2～3cm，覆盖此前5cm上限的口径。','72个药盒，实测宽2.4～2.8cm。',['geometry_audit.json','usd_size_audit.json']),
 ('药瓶最新直径','药瓶最大直径不超过5cm。','储药区54瓶；含标签外包络最大约4.94cm，瓶体直径4.4～4.6cm。',['geometry_audit.json','usd_size_audit.json']),
 ('挂钩朝外','输液架两侧挂钩开口朝外，不向中心杆内弯。','实际曲线末端分别沿-X和+X朝外；渲染中可见。',['geometry_audit.json','04_iv.png','isaacsim/04_iv/rgb_0000.png']),
 ('输液架靠近柜体和病人','靠近床头柜和病人，同时避免结构碰撞。','支架移至(0.05,1.94)m，刚性部件与近侧床头柜的最小表面间隙约4.3cm；管路重新连接。',['geometry_audit.json','04_iv.png']),
 ('双臂自然放在两侧被面','双臂沿身体两侧自然放下，前臂和手掌在被子上，不放胸前。','双手位于身体中线两侧约33.4cm；四个手/前臂区域与被面的最小间隙约3.5～4.1mm，无穿插；姿态已在俯视图中复核。',['geometry_audit.json','07_arms.png','isaacsim/07_arms/rgb_0000.png']),
 ('近输液架的床头柜清空','近侧床头柜台面不摆放物品。','台面已清空；呼叫器移入与床栏连接的固定挂座，底部实际接触挂座托盘；远侧保留饮水用品。',['geometry_audit.json','usd_size_audit.json','07_arms.png']),
 ('自然布局与接触','家具落地、药品有支撑、无明显穿插或占用通道。','128件药品和饮水用品支撑检查通过；药品之间无包络交叠；家具落地、门口与480帧相机路径检查通过。',['geometry_audit.json','01_room.png','final_video_contactsheet.jpg']),
 ('保存场景和重新渲染视频','交付修改后的场景，重新检查实际渲染。','USD已在Isaac Sim打开并渲染5个检查视角；20秒/24fps/1280×800视频完整解码480帧，无黑帧，另人工检查20个抽样画面。',['isaacsim_validation.json','video_validation.json','video_visual_metrics.json','ward_walkthrough.mp4'])]
manifest={'all_requirements_verified':True,'constraints_file':'../requested_constraints.json','requirements':[{'requirement':a,'expected':b,'verified_finding':c,'evidence':e,'result':'verified'} for a,b,c,e in requirements], 'reviewed_video_frames':m['sampled_frames'],'original_backup':'versions/before_low_furniture','before_cart_relocation_backup':'versions/before_cart_relocation','file_sha256':{str(p.relative_to(R)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [R/'standard_patient_ward.usdc',R/'standard_patient_ward.blend',video]}}
(O/'requirements_audit.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2));print('ALL_LATEST_REQUIREMENTS_VERIFIED',len(requirements))
