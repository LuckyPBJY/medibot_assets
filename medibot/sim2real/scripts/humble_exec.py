"""Run a command in the user-owned Jammy/Humble environment with workspace mounted."""
from pathlib import Path
import argparse,os,subprocess,sys
ROOT=Path(__file__).resolve().parents[3]
STORE=Path(os.environ.get('MEDIBOT_ROS_STORE',str(Path.home()/'.local/share/medibot/ros_humble')))

def main():
    parser=argparse.ArgumentParser();parser.add_argument('command',nargs=argparse.REMAINDER)
    args=parser.parse_args();command=args.command
    if command and command[0]=='--':command=command[1:]
    if not command:parser.error('A command is required')
    if not (STORE/'rootfs/opt/ros/humble/setup.bash').exists():
        parser.error('Humble environment is missing; run bootstrap_humble.py first')
    env={**os.environ,'PROOT_NO_SECCOMP':'1'}
    # DDS stays in the host network namespace. UDP-only avoids cross-rootfs SHM locks.
    bind=[str(STORE/'tools/usr/bin/proot'),'-0','-r',str(STORE/'rootfs'),'-b','/dev','-b','/proc','-b','/sys',
        '-b','/etc/resolv.conf:/etc/resolv.conf','-b',str(ROOT)+':/workspace','-w','/workspace']
    setup='source /opt/ros/humble/setup.bash; if [ -f /workspace/medibot/sim2real/ros_ws/install/setup.bash ]; then source /workspace/medibot/sim2real/ros_ws/install/setup.bash; fi; exec "$@"'
    settings=['/usr/bin/env','LANG=C.UTF-8','ROS_DISTRO=humble','RMW_IMPLEMENTATION=rmw_fastrtps_cpp',
        'ROS_DOMAIN_ID='+os.environ.get('ROS_DOMAIN_ID','42'),
        'FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/medibot/sim2real/config/fastdds.xml',
        'PYTHONPATH=/workspace/medibot/sim2real/src',
        '/bin/bash','-c',setup,'medibot-humble',*command]
    if os.environ.get('MEDIBOT_ROS_RUNTIME','namespace')=='proot':
        return subprocess.call(bind+settings,env=env)
    # Run ROS natively after installation. PRoot is useful for package bootstrap,
    # but ptrace is unsuitable for a multithreaded realtime-ish control process.
    # These mounts exist only in a fresh unprivileged user/mount namespace.
    for name in ['dev','proc','workspace']:(STORE/'rootfs'/name).chmod(0o755)
    enter='guest_root="$1"; project_root="$2"; shift 2; mount --make-rprivate /; mount --bind "$project_root" "$guest_root/workspace"; mount --rbind /dev "$guest_root/dev"; mount -t proc proc "$guest_root/proc"; exec /usr/sbin/chroot "$guest_root" "$@"'
    return subprocess.call(['unshare','--user','--map-root-user','--mount','--pid','--fork','--kill-child',
        '/bin/bash','-ec',enter,'medibot-humble',str(STORE/'rootfs'),str(ROOT),*settings],env=env)

if __name__=='__main__':raise SystemExit(main())
