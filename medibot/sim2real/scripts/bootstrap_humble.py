"""Install an isolated Ubuntu Jammy/Humble build environment without host sudo.

Uses the official Ubuntu base archive and ROS apt repository. PRoot is used only
inside a user-owned rootfs; no host apt, Docker configuration or user groups change.
"""
from pathlib import Path
import hashlib, os, shutil, subprocess, tarfile, urllib.request

STORE=Path(os.environ.get('MEDIBOT_ROS_STORE',str(Path.home()/'.local/share/medibot/ros_humble')))
ROOT=STORE/'rootfs'
TOOLS=STORE/'tools'
def download(url,path,sha=None):
    path.parent.mkdir(parents=True,exist_ok=True)
    if not path.exists():
        temp=path.with_suffix(path.suffix+'.download')
        subprocess.run(['curl','--fail','--location','--retry','3','--connect-timeout','20','--output',str(temp),url],check=True)
        temp.replace(path)
    if sha:
        assert hashlib.sha256(path.read_bytes()).hexdigest()==sha, path

def run(command):
    proot=TOOLS/'usr/bin/proot'
    env={**os.environ,'PROOT_NO_SECCOMP':'1'}
    subprocess.run([str(proot),'-0','-r',str(ROOT),'-b','/dev','-b','/proc','-b','/sys',
        '-b','/etc/resolv.conf:/etc/resolv.conf',
        '-b',str(Path(__file__).resolve().parents[3])+':/workspace','-w','/root',
        '/usr/bin/env','DEBIAN_FRONTEND=noninteractive','LANG=C.UTF-8',
        '/bin/bash','-ec',command],env=env,check=True)

def main():
    STORE.mkdir(parents=True,exist_ok=True)
    # Ubuntu's PRoot 5.1 predates statx and mis-translates Jammy's file lookups.
    # Build the pinned upstream version using host libtalloc and a local header.
    dev=STORE/'libtalloc-dev_2.4.2-1build2_amd64.deb'
    download('https://archive.ubuntu.com/ubuntu/pool/main/t/talloc/'+dev.name,dev,
        'df3168d1dde37a058cdbc2799fd4e4c760b79e30073fb6eaae092490df2a5999')
    subprocess.run(['dpkg-deb','-x',str(dev),str(TOOLS)],check=True)
    source=STORE/'proot-src';commit='bd5a5f63d72f8210d8cee76195eb9f0749e5bd70'
    if not source.exists():
        subprocess.run(['git','clone','--depth','1','--branch','v5.4.0','https://github.com/proot-me/proot.git',str(source)],check=True)
    assert subprocess.check_output(['git','-C',str(source),'rev-parse','HEAD'],text=True).strip()==commit
    if not (source/'src/proot').exists():
        subprocess.run(['make','-C',str(source/'src'),'-j4',
            'CFLAGS=-g -O2 -I'+str(TOOLS/'usr/include'),
            'LDFLAGS=-Wl,--no-as-needed -l:libtalloc.so.2',
            'HAS_SWIG=','HAS_PYTHON_CONFIG='],check=True)
    binary=TOOLS/'usr/bin/proot';binary.parent.mkdir(parents=True,exist_ok=True)
    shutil.copy2(source/'src/proot',binary)
    archive=STORE/'ubuntu-base-22.04.5-base-amd64.tar.gz'
    download('https://cdimage.ubuntu.com/ubuntu-base/releases/22.04/release/'+archive.name,archive,
        '242cd8898b33ea806ef5f13b1076ed7c76f9f989d18384452f7166692438ff1a')
    if not (ROOT/'bin/bash').exists():
        ROOT.mkdir(exist_ok=True)
        subprocess.run(['tar','--extract','--gzip','--file',str(archive),'--directory',str(ROOT),'--no-same-owner'],check=True)
    sources=ROOT/'etc/apt/sources.list'
    certs=ROOT/'etc/ssl/certs';certs.mkdir(parents=True,exist_ok=True);certs.chmod(0o755)
    if not (certs/'ca-certificates.crt').exists():
        # Copy trust data; never bind the host certificate directory writable into apt.
        shutil.copytree('/etc/ssl/certs',certs,dirs_exist_ok=True,symlinks=False)
    sources.write_text(sources.read_text().replace('http://','https://'))
    (ROOT/'etc/apt/apt.conf.d/99medibot').write_text('APT::Sandbox::User "root";\nAcquire::Retries "3";\n')
    key=ROOT/'usr/share/keyrings/ros-archive-keyring.gpg'
    download('https://raw.githubusercontent.com/ros/rosdistro/master/ros.key',key)
    if key.read_bytes().startswith(b'-----BEGIN'):
        binary=key.with_suffix('.binary')
        subprocess.run(['gpg','--batch','--yes','--dearmor','--output',str(binary),str(key)],check=True)
        binary.replace(key)
    # Official ROS repository mirror with working TLS; apt verifies ROS signatures.
    # packages.ros.org currently presents a mismatched HTTPS certificate here.
    ros_repo=os.environ.get('MEDIBOT_ROS_APT_REPO','https://repo.ros2.org/ubuntu/main')
    (ROOT/'etc/apt/sources.list.d/ros2.list').write_text(f'deb [arch=amd64 signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] {ros_repo} jammy main\n')
    # Never start services during package installation in this rootfs.
    policy=ROOT/'usr/sbin/policy-rc.d';policy.write_text('#!/bin/sh\nexit 101\n');policy.chmod(0o755)
    print('HUMBLE_ROOTFS_APT',ROOT,flush=True)
    run('apt-get update && apt-get install -y --no-install-recommends ca-certificates build-essential cmake python3-colcon-common-extensions python3-yaml python3-numpy ros-humble-ros-base ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-robot-state-publisher ros-humble-xacro && apt-get clean')
    print('HUMBLE_ROOTFS_READY',ROOT,flush=True)

if __name__=='__main__':main()
