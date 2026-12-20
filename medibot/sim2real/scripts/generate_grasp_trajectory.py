"""Generate a prepared-pose vertical lift from the physical model; no ROS/objects."""
from pathlib import Path
import sys,json,hashlib
import numpy as np
HERE=Path(__file__).resolve().parents[1];MEDIBOT=HERE.parent
sys.path.insert(0,str(MEDIBOT/'scripts'))
from robot_grasp_kinematics import trajectory
result=trajectory(height=.07,steps=121)
data={'physical_urdf_sha256':hashlib.sha256((MEDIBOT/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf').read_bytes()).hexdigest(),
    'height_m':.07,'steps':121,'scope':'Prepared zero-hand pose, constant-orientation lift; not cabinet planning.',
    'arms':{s:{'names':names,'positions':q.tolist()} for s,(names,q) in result.items()}}
(HERE/'generated/grasp_trajectory.json').write_text(json.dumps(data,indent=2));print('GRASP_TRAJECTORY_GENERATED')
