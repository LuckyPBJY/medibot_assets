"""Install the Placo ROS-side dependency in the existing user-owned rootfs."""
from pathlib import Path
import subprocess,sys
from bootstrap_humble import run

def main():
    run('apt-get install -y --no-install-recommends python3-pip && apt-get clean')
    folder=Path(__file__).resolve().parent
    subprocess.run([sys.executable,str(folder/'humble_exec.py'),'--','python3','-m','pip','install',
        '--disable-pip-version-check','placo==0.9.25'],check=True)
    print('PICO_DEPENDENCIES_READY; host SDK Python is selected separately by launch_pico.py --sdk-python')

if __name__=='__main__':main()
