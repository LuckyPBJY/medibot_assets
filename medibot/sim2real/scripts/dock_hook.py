from delivery_route import Navigator
def wheel(steer,speeds):
    q[0,r.steer_i]=steer
    actual=robot.get_joint_positions()
    ref=q.copy()
    ref[0,active]+=6*(q[0,active]-actual[0,active])
    robot.set_joint_position_targets(ref)
    vel=np.zeros_like(q)
    vel[0,r.wheel_i]=speeds
    robot.set_joint_velocity_targets(vel)
    advance()
nav=Navigator(r,wheel)
def slide(x):
    for i in range(200):
        pos=nav.pose()
        e=x-pos[0]
        if abs(e)<.001:break
        vel=np.clip(2*e,-.12,.12)
        steer,speeds=r.base.kinematics.inverse([0,-vel,0],robot.get_joint_positions()[0,r.steer_i])
        if i==0:
            for j in range(240):wheel(steer,np.zeros(4))
        for j in range(8):wheel(steer,speeds)
    for j in range(100):wheel(steer,np.zeros(4))
    print('SLIDE',nav.pose(),flush=True)
slide(-.93)
nav.move(1,3.862,np.pi/2,.095)
print('DOCK',local(),flush=True)
np.save(OUT/'dock.npy',samples)
