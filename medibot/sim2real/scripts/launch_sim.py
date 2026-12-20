"""Select bundled Humble/Python 3.11 libraries without sourcing a system ROS build."""
from pathlib import Path
import os,subprocess,sys

def main():
    python=Path(os.environ.get('MEDIBOT_ISAAC_PYTHON',str(Path.home()/'miniconda3/envs/g1dwaq/bin/python')))
    if not python.is_file():raise SystemExit('Set MEDIBOT_ISAAC_PYTHON to the Python executable with Isaac Sim 5.1 installed')
    package=Path(subprocess.check_output([str(python),'-c',
        "import importlib.util;print(next(iter(importlib.util.find_spec('isaacsim').submodule_search_locations)))"],text=True).strip())
    bridge=package/'exts/isaacsim.ros2.bridge/humble'
    if not (bridge/'rclpy/rclpy').is_dir():raise SystemExit('Isaac 5.1 bundled Humble libraries not found')
    here=Path(__file__).resolve().parents[1]
    env={**os.environ,'ROS_DISTRO':'humble','RMW_IMPLEMENTATION':'rmw_fastrtps_cpp',
        'ROS_DOMAIN_ID':os.environ.get('ROS_DOMAIN_ID','42'),
        'FASTRTPS_DEFAULT_PROFILES_FILE':str(here/'config/fastdds.xml'),
        'PYTHONPATH':str(bridge/'rclpy')+os.pathsep+str(here/'src'),
        'LD_LIBRARY_PATH':str(bridge/'lib')+os.pathsep+os.environ.get('LD_LIBRARY_PATH','')}
    # Custom arguments are only for isaac_backend.py; no CAN/real hardware program is launched.
    return subprocess.call([str(python),str(here/'scripts/isaac_backend.py'),*sys.argv[1:]],env=env)

if __name__=='__main__':raise SystemExit(main())
