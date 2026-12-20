import numpy as np
from scipy.spatial.transform import Rotation as R
from delivery_ik import down

def trajectory(arm,state,q,center=(-1.56,4.35),debug=False):
    base=R.from_quat(state[[4,5,6,3]]).as_matrix()
    bottle=R.from_quat(state[[47,48,49,46]]).as_matrix()
    tool=arm.fk(q)
    relative=tool[:3,:3].T@base.T@bottle
    offset=tool[:3,:3].T@(base.T@(state[36:39]-state[:3])-tool[:3,3])
    path=[(-.145,.95,0),(-.087,.971,21),(-.055,.968,33),(-.035,.954,35),(-.018,.939,35),(-.003,.927,27),(0,.924,14),(0,.922,0)]
    for x,z,p in path:
        rot=R.from_euler('x',180-p,degrees=True).as_matrix()
        ring=np.array([center[0],center[1]+x,z])
        wrist=base.T@rot@relative.T
        pos=base.T@(ring+.07*rot[:,2]-state[:3])-wrist@offset
        q=arm.solve(pos,wrist,q,debug)
        yield q
