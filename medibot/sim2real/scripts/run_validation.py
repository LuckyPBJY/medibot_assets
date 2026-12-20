"""Reproduce controller, chassis, TF/safety and real-contact grasp verification."""
from pathlib import Path
import argparse,hashlib,json,os,signal,subprocess,sys,time
from launch_lowlevel import stop

HERE=Path(__file__).resolve().parents[1];OUTPUT=HERE.parent/'analysis/sim2real'

def run_ros(script,args,logfile):
    with logfile.open('w') as log:
        subprocess.run([sys.executable,str(HERE/'scripts/humble_exec.py'),'--','python3',
            '/workspace/medibot/sim2real/scripts/'+script,*args],stdout=log,stderr=subprocess.STDOUT,check=True)

def group(scene,suites,video,fixtures=False,x=0.):
    command=[sys.executable,str(HERE/'scripts/launch_lowlevel.py'),'--scene',scene,'--duration','900','--video',str(video)]
    if fixtures:command.append('--grasp-fixtures')
    if 'frames_safety' in suites:command.append('--test-faults')
    if x:command.extend(['--x',str(x)])
    tag=scene+('_grasp' if fixtures else '')+('_wall' if x else '')
    logfile=OUTPUT/(tag+'_supervisor.log')
    with logfile.open('w') as log:
        process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            deadline=time.monotonic()+180
            while 'MEDIBOT_LOWLEVEL_STARTED' not in logfile.read_text(errors='replace'):
                assert process.poll() is None,'Simulation startup failed; see '+str(logfile)
                assert time.monotonic()<deadline,'Simulation startup timeout'
                time.sleep(.25)
            for suite in suites:
                print('VALIDATING',scene,suite,flush=True)
                report_path=OUTPUT/(suite+'_validation.json')
                if report_path.exists():report_path.unlink()
                if suite=='frames_safety':run_ros('validate_frames_safety.py',[],OUTPUT/'frames_safety_validation.log')
                elif suite=='coordination':run_ros('validate_coordination.py',[],OUTPUT/'coordination_validation.log')
                else:run_ros('validate_control_stack.py',['--suite',suite],OUTPUT/(suite+'_validation.log'))
                assert report_path.exists(),'Validator exited without a fresh report: '+suite
                assert json.loads(report_path.read_text())['passed'],'Validation failed: '+suite
                assert process.poll() is None,'Simulator exited during validation'
        finally:
            stop(process)
    for source,name in [(OUTPUT/'backend.log',tag+'_backend.log'),
                        (OUTPUT/'controllers.log',tag+'_controllers.log')]:
        if source.exists():(OUTPUT/name).write_bytes(source.read_bytes())

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--skip-build',action='store_true');args=parser.parse_args()
    OUTPUT.mkdir(parents=True,exist_ok=True)
    if not args.skip_build:
        run_ros('generate_control_description.py',[],OUTPUT/'generate_control.log')
        with (OUTPUT/'hardware_build.log').open('w') as log:
            subprocess.run([sys.executable,str(HERE/'scripts/humble_exec.py'),'--','bash','-ec',
                'cd /workspace/medibot/sim2real/ros_ws; colcon build --packages-select medibot_isaac_hardware --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo'],stdout=log,stderr=subprocess.STDOUT,check=True)
    subprocess.run([sys.executable,str(HERE/'scripts/generate_grasp_trajectory.py')],check=True)
    subprocess.run([sys.executable,str(HERE/'scripts/generate_collision_bounds.py')],check=True)
    group('ward',['motion','base','coordination','frames_safety'],OUTPUT/'ward_lowlevel.mp4')
    group('ward',['wall'],OUTPUT/'ward_wall_contact.mp4',x=2.6)
    group('empty',['grasp'],OUTPUT/'physical_grasp.mp4',fixtures=True)
    reports={name:json.loads((OUTPUT/(name+'_validation.json')).read_text()) for name in ['motion','base','coordination','frames_safety','wall','grasp']}
    assert all(r['passed'] for r in reports.values())
    for name in ['motion','base','coordination','wall','grasp']:
        assert reports[name]['runtime_status']['rejected_commands']==0,(name,reports[name]['runtime_status'])
    import imageio.v2 as imageio
    videos=[]
    for name in ['ward_lowlevel.mp4','ward_wall_contact.mp4','physical_grasp.mp4']:
        path=OUTPUT/name;reader=imageio.get_reader(path);meta=reader.get_meta_data();frames=0
        for frame in reader:assert frame.shape==(720,960,3);frames+=1
        reader.close();assert frames>100
        videos.append({'file':str(path),'frames':frames,'fps':meta['fps'],'duration_s':frames/meta['fps'],
            'sha256':hashlib.sha256(path.read_bytes()).hexdigest()})
    files=[p for folder in ['src','scripts','config','ros_ws/src'] for p in (HERE/folder).rglob('*')
        if p.is_file() and '__pycache__' not in p.parts]
    fingerprint={str(p.relative_to(HERE)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    data={'reference_main_commit':'ab9c7b67c577ecfac2c182d27a181b0110514dee','passed':True,
        'physical_urdf_sha256':hashlib.sha256((HERE.parent/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf').read_bytes()).hexdigest(),
        'reports':{name:str(OUTPUT/(name+'_validation.json')) for name in reports},'source_sha256':fingerprint,'videos':videos,
        'scope':'Free-base ROS 2 Humble ros2_control/PhysX controller and ward chassis verification; prepared original-ward-object pinch/lift/release; no policy, real hardware or autonomous cabinet retrieval.',
        'calibration_pending':['Real joint zero/kinematic and tool calibration','Effective wheel radius and 364/370 mm track discrepancy','Measured actuator force, response and friction identification','Effort telemetry is not available in this backend.']}
    (OUTPUT/'validation.json').write_text(json.dumps(data,indent=2));print('LOWLEVEL_VALIDATION_PASSED',json.dumps(data),flush=True)

if __name__=='__main__':main()
