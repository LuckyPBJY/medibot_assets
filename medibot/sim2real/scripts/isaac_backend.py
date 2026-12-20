"""Isaac entry point. Environment is prepared by launch_sim.py before Python starts."""
from pathlib import Path
import argparse,sys,os
parser=argparse.ArgumentParser()
parser.add_argument('--gui',action='store_true');parser.add_argument('--scene',choices=['empty','ward','floor'],default='empty')
parser.add_argument('--x',type=float,default=0);parser.add_argument('--y',type=float,default=0)
parser.add_argument('--duration',type=float,default=0);parser.add_argument('--video')
parser.add_argument('--preview-image',help='Atomic live RGB image for an independent viewer')
parser.add_argument('--no-pacing',action='store_true')
parser.add_argument('--grasp-fixtures',action='store_true',help='Prepared ward medicine on chassis deck, for physical validation only')
parser.add_argument('--test-faults',action='store_true',help='Enable test-only feedback fault service and diagnostic state tap')
args=parser.parse_args()
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
from isaacsim import SimulationApp
gui_settings=['--/app/renderer/skipWhileMinimized=0','--/app/renderer/sleepMsOnFocus=0',
    '--/app/renderer/sleepMsOutOfFocus=0','--/rtx/ecoMode/enabled=false',
    '--/app/vsync=false','--/app/runLoops/present/rateLimitEnabled=false'] if args.gui else []
app=SimulationApp({'headless':not args.gui,'width':960,'height':720,'extra_args':gui_settings})
exit_code=0
try:
    from isaacsim.core.utils.extensions import enable_extension
    enable_extension('isaacsim.asset.importer.urdf');enable_extension('isaacsim.ros2.bridge')
    from medibot_lowlevel.isaac_runtime import Runtime
    runtime=Runtime(app,args);runtime.run()
except KeyboardInterrupt:
    exit_code=0
except BaseException:
    import traceback
    traceback.print_exc();exit_code=1
finally:
    # Explicit exit status before Kit shutdown (which may terminate the process).
    if exit_code:sys.stdout.flush();sys.stderr.flush();os._exit(exit_code)
    app.close()
