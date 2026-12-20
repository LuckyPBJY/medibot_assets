"""Read installed XRoboToolkit SDK in its Python environment; no ROS imports."""
from pathlib import Path
import argparse,json,signal,socket,sys,time
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from medibot_lowlevel.xr_protocol import PORT,validate_frame

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--port',type=int,default=PORT);args=parser.parse_args()
    import xrobotoolkit_sdk as sdk
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sdk.init();running=True;previous=0
    def stop(*_):
        nonlocal running
        running=False
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    print('PICO_SDK_READY: waiting for advancing headset timestamps',flush=True)
    try:
        while running:
            stamp=int(sdk.get_time_stamp_ns())
            if stamp>0 and stamp!=previous:
                packet={'version':1,'sent_monotonic_s':time.monotonic(),'device_timestamp_ns':stamp}
                for side in ['left','right']:
                    packet[side]={'pose':list(getattr(sdk,'get_'+side+'_controller_pose')()),
                        'axis':list(getattr(sdk,'get_'+side+'_axis')()),
                        'grip':float(getattr(sdk,'get_'+side+'_grip')()),'trigger':float(getattr(sdk,'get_'+side+'_trigger')())}
                packet['buttons']=[int(getattr(sdk,'get_'+name)()) for name in
                    ['A_button','B_button','X_button','Y_button','left_menu_button','right_menu_button','left_axis_click','right_axis_click']]
                try:
                    validate_frame(packet);sock.sendto(json.dumps(packet,allow_nan=False).encode(),('127.0.0.1',args.port))
                except ValueError:pass
                previous=stamp
            time.sleep(1/120)
    finally:sdk.close();sock.close()

if __name__=='__main__':main()
