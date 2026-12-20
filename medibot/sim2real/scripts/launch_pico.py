"""Launch physical Isaac + main-compatible Pico control, never real CAN drivers."""
from pathlib import Path
import argparse,fcntl,os,signal,subprocess,sys,time
from launch_lowlevel import stop

HERE=Path(__file__).resolve().parents[1];OUT=HERE.parent/'analysis/sim2real/pico'
SDK_PYTHON=Path('/home/fsh/miniconda3/envs/xrteleop/bin/python')
SERVICE=Path('/opt/apps/roboticsservice')

def service_running():
    for path in Path('/proc').glob('[0-9]*/comm'):
        try:
            if path.read_text().strip()=='RoboticsService':return True
            if path.read_text().strip().startswith('RoboticsService'):return True
        except (OSError,ProcessLookupError):pass
    return False

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--headless',action='store_true');parser.add_argument('--scene',choices=['ward','empty','floor'],default='ward')
    parser.add_argument('--build',action='store_true');parser.add_argument('--video')
    parser.add_argument('--mock-input',action='store_true',help='Test only: omit SDK sender; inject local packets externally')
    parser.add_argument('--sdk-python',default=str(SDK_PYTHON));args=parser.parse_args()
    lock=open('/tmp/medibot-pico-'+str(os.getuid())+'.lock','w')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:parser.error('Pico simulation launcher is already running')
    if not args.headless:
        display=os.environ.get('DISPLAY','')
        local_number=display[1:].split('.')[0] if display.startswith(':') else None
        if not display or (local_number is not None and not Path('/tmp/.X11-unix/X'+local_number).exists()):
            candidates=list(Path('/tmp/.X11-unix').glob('X[0-9]*'))
            if len(candidates)==1:
                os.environ['DISPLAY']=':'+candidates[0].name[1:]
                print('Using active local display '+os.environ['DISPLAY'],flush=True)
        authority=Path('/run/user')/str(os.getuid())/'gdm/Xauthority'
        if not os.environ.get('XAUTHORITY') and authority.exists():os.environ['XAUTHORITY']=str(authority)
    OUT.mkdir(parents=True,exist_ok=True);processes=[];logs=[];viewer=None
    def start(command,name,**kwargs):
        log=(OUT/name).open('w');logs.append(log)
        process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True,**kwargs)
        processes.append(process);return process
    def request_stop(*_):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,request_stop)
    try:
        subprocess.run([sys.executable,str(HERE/'scripts/humble_exec.py'),'--','python3','-c','import placo; import rclpy'],check=True)
        command=[sys.executable,str(HERE/'scripts/launch_lowlevel.py'),'--scene',args.scene]
        # Run the physical engine independently of the desktop window. Native
        # Kit UI stalls (e.g. locked desktop) must not interrupt hardware feedback.
        if not args.headless:command.extend(['--preview-image',str(OUT/'live_rgb.jpg')])
        if args.build:command.append('--build')
        if args.video:command.extend(['--video',args.video])
        simulator=start(command,'simulator.log');deadline=time.monotonic()+180
        while 'MEDIBOT_LOWLEVEL_STARTED' not in (OUT/'simulator.log').read_text(errors='replace'):
            if simulator.poll() is not None:raise RuntimeError('Simulation failed; see '+str(OUT/'simulator.log'))
            if time.monotonic()>deadline:raise RuntimeError('Simulation startup timed out')
            time.sleep(.25)
        # Wait for active controllers before adding command producers.
        ready=start([sys.executable,str(HERE/'scripts/humble_exec.py'),'--','python3','/workspace/medibot/sim2real/scripts/pico_ready.py'],'ready.log')
        while ready.poll() is None:
            if simulator.poll() is not None:raise RuntimeError('Simulation exited during controller startup; see '+str(OUT/'simulator.log'))
            time.sleep(.1)
        if ready.returncode:raise RuntimeError('Controller readiness failed; see '+str(OUT/'ready.log'))
        processes.remove(ready)
        start([sys.executable,str(HERE/'scripts/humble_exec.py'),'--','python3','/workspace/medibot/sim2real/scripts/pico_ros_stack.py'],'ros_teleop.log')
        if not args.headless:viewer=start([sys.executable,str(HERE/'scripts/pico_viewer.py'),str(OUT/'live_rgb.jpg')],'viewer.log')
        if not args.mock_input:
            env={k:v for k,v in os.environ.items() if 'proxy' not in k.lower()}
            env['LD_LIBRARY_PATH']=':'.join([str(SERVICE),str(SERVICE/'lib'),str(SERVICE/'SDK/x64')])
            if not service_running():start([str(SERVICE/'RoboticsServiceProcess')],'pc_service.log',cwd=str(SERVICE),env=env)
            start([args.sdk_python,str(HERE/'scripts/pico_sdk_sender.py')],'sdk_sender.log',env=env)
        print('MEDIBOT_PICO_STARTED logs='+str(OUT)+'; waiting for headset; X=left setup, A=right setup',flush=True)
        while all(p.poll() is None for p in processes):time.sleep(.25)
        if viewer is not None and viewer.poll() is not None:return viewer.returncode
        raise RuntimeError('A required Pico/simulation component exited; see '+str(OUT))
    except KeyboardInterrupt:return 0
    finally:
        for process in reversed(processes):stop(process)
        for log in logs:log.close()
        lock.close()

if __name__=='__main__':raise SystemExit(main())
