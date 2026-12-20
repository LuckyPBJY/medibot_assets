"""Run a ROS-only diagnostic with Isaac's bundled Python 3.11 Humble interfaces."""
from pathlib import Path
import os,subprocess,sys

def main():
    here=Path(__file__).resolve().parents[1]
    python=Path(os.environ.get('MEDIBOT_ISAAC_PYTHON',str(Path.home()/'miniconda3/envs/g1dwaq/bin/python')))
    package=Path(subprocess.check_output([str(python),'-c',"import importlib.util;print(next(iter(importlib.util.find_spec('isaacsim').submodule_search_locations)))"],text=True).strip())
    bridge=package/'exts/isaacsim.ros2.bridge/humble'
    env={**os.environ,'ROS_DISTRO':'humble','ROS_DOMAIN_ID':os.environ.get('ROS_DOMAIN_ID','42'),
        'RMW_IMPLEMENTATION':'rmw_fastrtps_cpp','FASTRTPS_DEFAULT_PROFILES_FILE':str(here/'config/fastdds.xml'),
        'PYTHONPATH':str(bridge/'rclpy')+os.pathsep+str(here/'src'),
        'LD_LIBRARY_PATH':str(bridge/'lib')+os.pathsep+os.environ.get('LD_LIBRARY_PATH','')}
    return subprocess.call([str(python),*sys.argv[1:]],env=env)

if __name__=='__main__':raise SystemExit(main())
