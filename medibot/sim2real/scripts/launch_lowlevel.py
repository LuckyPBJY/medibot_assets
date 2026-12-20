"""Start the free-base Isaac backend and the pinned-main-compatible ROS controllers."""
from pathlib import Path
import argparse,os,signal,subprocess,sys,time

HERE=Path(__file__).resolve().parents[1]
ANALYSIS=HERE.parents[0]/'analysis/sim2real'

def stop(process):
    if process.poll() is not None:return
    for sig,timeout in [(signal.SIGINT,8),(signal.SIGTERM,3),(signal.SIGKILL,3)]:
        try:os.killpg(process.pid,sig)
        except ProcessLookupError:return
        try:process.wait(timeout=timeout);return
        except subprocess.TimeoutExpired:pass

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--mode',choices=['forward','trajectory'],default='forward')
    parser.add_argument('--scene',choices=['empty','ward','floor'],default='empty')
    parser.add_argument('--gui',action='store_true');parser.add_argument('--video')
    parser.add_argument('--preview-image')
    parser.add_argument('--duration',type=float,default=0)
    parser.add_argument('--x',type=float,default=0);parser.add_argument('--y',type=float,default=0)
    parser.add_argument('--build',action='store_true')
    parser.add_argument('--grasp-fixtures',action='store_true')
    parser.add_argument('--test-faults',action='store_true')
    args=parser.parse_args();ANALYSIS.mkdir(parents=True,exist_ok=True)
    if args.build:
        subprocess.run([sys.executable,str(HERE/'scripts/humble_exec.py'),'--','bash','-ec',
            'python3 /workspace/medibot/sim2real/scripts/generate_control_description.py; cd /workspace/medibot/sim2real/ros_ws; colcon build --packages-select medibot_isaac_hardware --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo'],check=True)
    if not (HERE/'ros_ws/install/setup.bash').exists():
        parser.error('Build the Humble hardware package first with --build (bootstrap_humble.py prepares dependencies)')
    backend_log=ANALYSIS/'backend.log';control_log=ANALYSIS/'controllers.log'
    command=[sys.executable,str(HERE/'scripts/launch_sim.py'),'--scene',args.scene,'--x',str(args.x),'--y',str(args.y),'--duration',str(args.duration)]
    if args.gui:command.append('--gui')
    if args.video:command.extend(['--video',args.video])
    if args.preview_image:command.extend(['--preview-image',args.preview_image])
    if args.grasp_fixtures:command.append('--grasp-fixtures')
    if args.test_faults:command.append('--test-faults')
    processes=[];handles=[]
    try:
        log=backend_log.open('w');handles.append(log)
        backend=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);processes.append(backend)
        deadline=time.monotonic()+120
        while 'MEDIBOT_PHYSX_READY' not in backend_log.read_text(errors='replace'):
            if backend.poll() is not None:raise RuntimeError('Isaac backend exited; see '+str(backend_log))
            if time.monotonic()>deadline:raise RuntimeError('Isaac startup timed out; see '+str(backend_log))
            time.sleep(.25)
        log=control_log.open('w');handles.append(log)
        controllers=subprocess.Popen([sys.executable,str(HERE/'scripts/humble_exec.py'),'--',
            'python3','/workspace/medibot/sim2real/scripts/control_stack.py','--mode',args.mode],
            stdout=log,stderr=subprocess.STDOUT,start_new_session=True);processes.append(controllers)
        print('MEDIBOT_LOWLEVEL_STARTED', 'mode='+args.mode,'backend_log='+str(backend_log),'controllers_log='+str(control_log),flush=True)
        while all(p.poll() is None for p in processes):time.sleep(.25)
        if controllers.poll() is not None and backend.poll() is None:
            raise RuntimeError('ROS control stack exited; see '+str(control_log))
        return backend.returncode or 0
    except KeyboardInterrupt:return 0
    finally:
        for process in reversed(processes):stop(process)
        for handle in handles:handle.close()

if __name__=='__main__':raise SystemExit(main())
