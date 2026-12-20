"""Audit the timing and continuity of the measured delivery trajectory."""
import numpy as np
from pathlib import Path
import json,subprocess,sys
out=Path(__file__).resolve().parents[2]/'analysis/delivery'
parts=[np.load(out/'room1.npy')[:2493],np.load(out/'carton.npy')[:423],np.load(out/'hung.npy')]
states=np.concatenate(parts)
assert np.array_equal(parts[0][:1887],np.load(out/'pack_states.npy'))
np.save(out/'episode_01.npy',states)
labels=['base','basket','bottle','carton']
jumps=[np.linalg.norm(np.diff(states[:,i:i+3],axis=0),axis=1) for i in (0,33,36,39)]
seams=np.cumsum(list(map(len,parts)))[:-1]-1
checks=dict(
    continuous=all(d.max()<.08 for d in jumps),
    seams=all(d[seams].max()<.003 for d in jumps),
    bottle_grasp=states[150,38]>.57 and .02<states[150,29]<.026,
    carton_grasp=states[450,41]>.65 and .009<states[450,29]<.016,
    basket_grasp=states[701,35]>.60 and .003<states[701,31]<.007,
    stand_basket=abs(states[-1,35]-.48)<.001,
    table_carton=abs(states[-1,41]-.501)<.002,
    carton_table_xy=(-1.28<states[-1,39]<-.8 and 4.22<states[-1,40]<4.78),
    bottle_table=np.all(np.abs(parts[2][245:420,38]-.501)<.002),
    bottle_table_xy=np.all((parts[2][245:420,36]>-1.28)&(parts[2][245:420,36]<-.8)&(parts[2][245:420,37]>4.22)&(parts[2][245:420,37]<4.78)),
    left_regrasp=parts[2][609,38]>.83 and .02<parts[2][609,29]<.025,
    hook=all(json.loads((out/'delivery_hook_checks.json').read_text())['checks'].values()),
    carry=all(json.loads((out/'room1_transport.json').read_text())['checks'].values()))
result={'samples':len(states),'checks':{k:bool(v) for k,v in checks.items()},'max_step_m':dict(zip(labels,[float(d.max()) for d in jumps])),'checkpoint_displacements_mm':dict(zip(labels,[(1000*d[seams]).tolist() for d in jumps]))}
print(result)
(out/'episode_01_checks.json').write_text(json.dumps(result,indent=2))
assert all(checks.values())
