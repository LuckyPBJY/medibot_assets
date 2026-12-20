"""Validate basket transport from the recorded 30 Hz physics states."""
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R
import json,sys
out=Path(__file__).resolve().parents[2]/'analysis/delivery'
name=sys.argv[1] if len(sys.argv)>1 else 'pack_states'
states=np.load(out/(name+'.npy'))
start=0 if name.startswith('outbound') else 702
end=int(sys.argv[2]) if len(sys.argv)>2 else len(states)
a=states[start:end]
basket=a[:,33:36]
rotation=R.from_quat(a[:,[43,44,45,42]])
body=R.from_quat(a[:,[4,5,6,3]])
handle=basket+rotation.apply([0,-.0605,.1585])
offset=body.inv().apply(handle-a[:,:3])-[.614,-.154,.484]
rel=[rotation.inv().apply(a[:,i:i+3]-basket) for i in [36,39]]
checks={'hand_at_handle':np.linalg.norm(offset,axis=1).max()<.02,
        'grip_closed_on_handle':a[:,31].min()>.003 and a[:,31].max()<.007,
        'above_floor':basket[:,2].min()>.58,
        'carton_and_bottle_inside':all((np.abs(v[:,:2])<[.09,.06]).all() and v[:,2].min()>.002 and v[:,2].max()<.11 for v in rel),
        'no_base_jumps':np.linalg.norm(np.diff(a[:,:2],axis=0),axis=1).max()<.05}
stats={'frames':len(a),'time_s':len(a)/30,'path_m':np.linalg.norm(np.diff(a[:,:2],axis=0),axis=1).sum(),
       'max_handle_offset_m':np.linalg.norm(offset,axis=1).max(),'end_xy':a[-1,:2].tolist(),
       'max_step_m':np.linalg.norm(np.diff(a[:,:2],axis=0),axis=1).max()}
report={'checks':{k:bool(v) for k,v in checks.items()},'stats':stats}
print(report)
(out/(name+'_transport.json')).write_text(json.dumps(report,indent=2,default=float))
assert all(checks.values())
