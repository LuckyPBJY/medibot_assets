"""Independent URDF FK comparison for the actual Placo adapter model."""
import json
from pathlib import Path
import numpy as np
import placo
from pico_ik import build_ik_urdf
from medibot_lowlevel.model import Model,ARM_NAMES,MEDIBOT

def main():
    model=Model();path=build_ik_urdf();errors=[];rng=np.random.default_rng(405)
    try:
        robot=placo.RobotWrapper(path)
        for _ in range(20):
            values={n:float(rng.uniform(max(-.3,model.joints[n].lower),min(.3,model.joints[n].upper))) for names in ARM_NAMES.values() for n in names}
            for name,value in values.items():robot.set_joint(name,value)
            robot.update_kinematics();frames=model.fk(values)
            for side in ARM_NAMES:
                frame=f'openarm_{side}_hand_tcp'
                errors.append(float(np.max(np.abs(robot.get_T_world_frame(frame)-frames[frame]))))
        result={'passed':max(errors)<1e-10,'poses':20,'max_transform_element_error':max(errors),
            'joint_mapping':'Placo get_joint_offset by name, no fixed q slices','source_urdf':str(model.path)}
        (MEDIBOT/'analysis/sim2real/pico/kinematics_validation.json').write_text(json.dumps(result,indent=2));print(json.dumps(result));assert result['passed']
    finally:Path(path).unlink()

if __name__=='__main__':main()
