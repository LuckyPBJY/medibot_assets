"""Generate common control parameters from the pinned real robot main sources.

Does not change physical geometry or claim identification of actuator dynamics.
"""
from pathlib import Path
import ast,hashlib,json,re,sys,xml.etree.ElementTree as ET
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from medibot_lowlevel.model import SIM2REAL

def source_parameters():
    import yaml
    ref=SIM2REAL/'reference/main';manifest=json.loads((ref/'manifest.json').read_text())
    for item in manifest['source_snapshots']:
        assert hashlib.sha256((ref/item['file']).read_bytes()).hexdigest()==item['sha256'],item['file']
    header=(ref/'hardware.hpp').read_text()
    def scalar(name):return float(re.search(r'\b'+name+r'\s*=\s*([-\d.]+)',header).group(1))
    gains={key:[float(x) for x in re.search(r'\bDEFAULT_'+key.upper()+r'\s*=\s*\{([^}]+)',header).group(1).split(',')][:7] for key in ['kp','kd']}
    teleop={}
    for node in ast.walk(ast.parse((ref/'ik_teleop_node.py').read_text())):
        if isinstance(node,ast.Call) and isinstance(node.func,ast.Attribute) and node.func.attr=='declare_parameter' and len(node.args)==2:
            teleop[ast.literal_eval(node.args[0])]=ast.literal_eval(node.args[1])
    base=yaml.safe_load((ref/'base_controller.yaml').read_text())['base_controller']['ros__parameters']
    xr={}
    for node in ast.walk(ast.parse((ref/'xr_bridge_node.py').read_text())):
        if isinstance(node,ast.Call) and isinstance(node.func,ast.Attribute) and node.func.attr=='declare_parameter' and len(node.args)==2:
            xr[ast.literal_eval(node.args[0])]=ast.literal_eval(node.args[1])
    teleop['xr_publish_rate_hz']=float(xr['publish_rate'])
    ranger=re.search(r'struct RangerMiniV3Params\s*\{(.*?)\};',(ref/'ranger_params.hpp').read_text(),re.S).group(1)
    ranger={key:float(value) for key,value in re.findall(r'double\s+(\w+)\s*=\s*([\d.]+)',ranger)}
    hand=ET.parse(ref/'hand.xacro').getroot();limit=next(n.find('limit') for n in hand.iter('joint') if n.get('name','').endswith('finger_joint1'))
    opening=scalar('GRIPPER_JOINT_0_POSITION');alpha=abs(scalar('GRIPPER_MOTOR_1_RADIANS'))/opening
    return {'commit':manifest['hardware_main_commit'],'gains':gains,'teleop':teleop,'base_teleop':base,'ranger':ranger,
        'gripper':{'open_m':opening,'closed_m':scalar('GRIPPER_JOINT_1_POSITION'),
            'motor_kp':scalar('GRIPPER_DEFAULT_KP'),'motor_kd':scalar('GRIPPER_DEFAULT_KD'),
            'motor_open_rad':scalar('GRIPPER_MOTOR_1_RADIANS'),'motor_closed_rad':scalar('GRIPPER_MOTOR_0_RADIANS'),
            'motor_radians_per_meter':alpha,'kp':scalar('GRIPPER_DEFAULT_KP')*alpha**2,
            'kd':scalar('GRIPPER_DEFAULT_KD')*alpha**2,'force_limit_N':float(limit.get('effort')),
            'max_velocity_m_s':float(limit.get('velocity'))},
        'controller_config':yaml.safe_load((ref/'controllers.yaml').read_text())}

def main():
    source=source_parameters();path=SIM2REAL/'config/robot.json';cfg=json.loads(path.read_text())
    assert source['commit']==cfg['reference_main_commit']
    cfg['arms'].update(source['gains']);cfg['arms'].update(max_velocity_rad_s=source['teleop']['max_joint_vel_rad_s'],max_acceleration_rad_s2=None,
        target_policy='main_direct',
        parameter_status='Arm gains and teleop velocity match pinned main; no additional estimated acceleration ramp. Motor response remains unmeasured.')
    cfg['gripper'].update(source['gripper']);cfg['gripper']['parameter_status']='MIT motor gains mapped by virtual work through main linear angle/travel relation: linear gains = motor gains * (dtheta/dx)^2. Force/velocity limits from main hand URDF; not measured jaw force.'
    cfg['teleop']={**source['teleop'],'base_linear_speed_m_s':source['base_teleop']['linear_speed'],
        'base_angular_speed_rad_s':source['base_teleop']['angular_speed'],'base_deadzone':source['base_teleop']['deadzone']}
    ranger=source['ranger'];cfg['base'].update(max_linear_speed_m_s=ranger['max_linear_speed'],max_angular_speed_rad_s=ranger['max_angular_speed'],
        hardware_driver_track_m=ranger['track'],hardware_driver_wheelbase_m=ranger['wheelbase'],driver_min_turn_radius_m=ranger['min_turn_radius'],
        driver_max_steer_rad=ranger['max_steer_angle_ackermann'],driver_max_parallel_steer_rad=ranger['max_steer_angle_parallel'],
        max_linear_acceleration_m_s2=None,max_angular_acceleration_rad_s2=None,steering_velocity_rad_s=None,alignment_stop_rad=None)
    cfg['base']['parameter_status']='Main driver limits/geometry are distinct from VR 0.1 m/s / 0.2 rad/s limits. Extra ROS acceleration/alignment filters removed. Physical CAD track remains 370 mm; control/odometry uses main nominal 364 mm. Wheel/steering gains and force limits are simulator estimates; firmware values unavailable.'
    path.write_text(json.dumps(cfg,indent=2)+'\n')
    report={'reference_main_commit':source['commit'],'matched_source_parameters':source,
        'physical_geometry_preserved':True,'physical_track_m':cfg['base']['model_track_m'],'driver_track_m':ranger['track'],
        'intentional_simulation_adaptations':['ROS simulation time and physical engine settings','Input heartbeat and timeout stop','Hold pose on startup; explicit X/A setup','Physical single-publisher joint state bridge'],
        'unidentified_hardware_parameters':['Chassis wheel/steering motor gains, force limits and actuator response','Actual effective rolling radius and CAD/driver track discrepancy','Actual gripper nonlinear linkage and jaw force; main mapping itself is approximate']}
    (SIM2REAL/'generated/main_parameter_alignment.json').write_text(json.dumps(report,indent=2)+'\n')
    print('MAIN_PARAMETERS_SYNCHRONIZED',source['commit'])

if __name__=='__main__':main()
