"""Local XR wire contract; source timestamps must advance even for still hands."""
import math,time

PORT=42425

def validate_frame(data,now=None):
    now=time.monotonic() if now is None else now
    if not isinstance(data,dict):raise ValueError('XR packet must be an object')
    if data.get('version')!=1:raise ValueError('Unsupported XR packet version')
    sent=float(data['sent_monotonic_s'])
    if not 0<=now-sent<=.3:raise ValueError('Expired XR packet')
    if int(data['device_timestamp_ns'])<=0:raise ValueError('No headset timestamp')
    result={}
    for side in ['left','right']:
        source=data[side]
        if not isinstance(source,dict):raise ValueError('Controller packet must be an object')
        pose=list(map(float,source['pose']))
        if len(pose)!=7 or not all(math.isfinite(x) for x in pose):raise ValueError('Invalid controller pose')
        norm=math.sqrt(sum(x*x for x in pose[3:]))
        if not .9<norm<1.1:raise ValueError('Invalid controller quaternion')
        pose[3:]=[x/norm for x in pose[3:]]
        values=[float(source[k]) for k in ['grip','trigger']]
        axes=list(map(float,source['axis']))
        if len(axes)!=2 or not all(math.isfinite(x) and -1<=x<=1 for x in axes):raise ValueError('Invalid joystick')
        if not all(math.isfinite(x) and 0<=x<=1 for x in values):raise ValueError('Invalid grip or trigger')
        result[side]={'pose':pose,'grip':values[0],'trigger':values[1],'axis':axes}
    buttons=data['buttons']
    if len(buttons)!=8 or any(x not in [0,1] for x in buttons):raise ValueError('Invalid buttons')
    result.update(buttons=buttons,device_timestamp_ns=int(data['device_timestamp_ns']),sent_monotonic_s=sent)
    return result
