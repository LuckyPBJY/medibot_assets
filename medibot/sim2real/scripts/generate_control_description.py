"""Generate ros2_control description from the exact physical URDF and pinned main YAML."""
from pathlib import Path
import hashlib,json,sys,xml.etree.ElementTree as ET
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from medibot_lowlevel.model import Model, SIM2REAL, CONTROLLED_ARM_NAMES

def main():
    import yaml
    model=Model();root=ET.parse(model.path).getroot()
    for old in list(root.findall('ros2_control')):root.remove(old)
    for mesh in root.findall('.//mesh'):
        mesh.set('filename',str((model.path.parent/mesh.get('filename')).resolve()))
    system=ET.SubElement(root,'ros2_control',{'name':'medibot_isaac_system','type':'system'})
    hardware=ET.SubElement(system,'hardware')
    ET.SubElement(hardware,'plugin').text='medibot_isaac_hardware/IsaacSystem'
    for key,value in [('command_topic',model.config['ros']['command_topic']),('state_topic',model.config['ros']['state_topic']),('state_timeout_s',model.config['ros']['state_timeout_s'])]:
        ET.SubElement(hardware,'param',{'name':key}).text=str(value)
    for name in CONTROLLED_ARM_NAMES:
        joint=ET.SubElement(system,'joint',{'name':name})
        ET.SubElement(joint,'command_interface',{'name':'position'})
        for kind in ['position','velocity','effort']:
            ET.SubElement(joint,'state_interface',{'name':kind})
    dest=SIM2REAL/'generated';dest.mkdir(exist_ok=True)
    ET.indent(root,space='  ');ET.ElementTree(root).write(dest/'robot.urdf',encoding='utf-8',xml_declaration=True)
    config=yaml.safe_load((SIM2REAL/'reference/main/controllers.yaml').read_text())
    config['controller_manager']['ros__parameters']['use_sim_time']=True
    config['joint_state_broadcaster']={'ros__parameters':{'use_local_topics':True,'use_sim_time':True}}
    for side in ['left','right']:
        config[f'{side}_gripper_controller']['ros__parameters']['use_sim_time']=True
        tc=config[f'{side}_joint_trajectory_controller']['ros__parameters']
        tc['use_sim_time']=True
    (dest/'controllers.yaml').write_text(yaml.safe_dump(config,sort_keys=False))
    metadata={'source_main_commit':model.config['reference_main_commit'],
        'physical_urdf_sha256':hashlib.sha256(model.path.read_bytes()).hexdigest(),
        'controller_urdf_sha256':hashlib.sha256((dest/'robot.urdf').read_bytes()).hexdigest(),
        'joint_state_authority':'Isaac runtime publishes actual full-robot /joint_states; controller broadcaster uses local topics.',
        'unsupported_commands':'Velocity/effort arm controllers remain inactive; this hardware backend exports position commands only.',
        'controlled_joints':list(CONTROLLED_ARM_NAMES)}
    (dest/'manifest.json').write_text(json.dumps(metadata,indent=2))
    print('CONTROL_DESCRIPTION_GENERATED',dest,flush=True)

if __name__=='__main__':main()
