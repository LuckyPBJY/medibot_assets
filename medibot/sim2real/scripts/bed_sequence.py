"""Bedside motion program for the PhysX trial session."""
def run(points,side='right'):
    for sec,x,y,z,pitch,yaw,g in points:
        grab_move(sec,[x,y,z],down(pitch,yaw),g,side)

def unload_on_table():
    resume(np.load(OUT/'carton.npy')[422])
    run([(1,.54,-.12,.366,30,-18,.035),(.85,.58,-.118,.229,32,-18,.032),
         (.4,.58,-.118,.229,32,-18,.004),(1,.53,-.125,.397,32,-18,.004),
         (1.1,.53,.002,.361,29,0,.004),(1,.59,.003,.232,32,0,.004),
         (.45,.59,.003,.232,32,0,.038),(.85,.52,-.006,.358,30,0,.038)])
    carry(1.4,right.home,.04)
    assert abs(objects.get_world_poses()[0][1,2]-.501)<.003
    np.save(OUT/'unload.npy',samples)

def pick_from_table():
    run([(1.55,.427,.148,.28,0,-5,.036),(.88,.427,.148,.181,0,-5,.036),
         (.43,.427,.148,.181,0,-5,.009),(.85,.427,.148,.28,0,-5,.009),
         (1,.484,.155,.397,37,-2,.009),(1.25,.535,.154,.524,90,0,.009)],'left')
    assert local()[0][1,2]>.50
    carry(.8,arm.home,.009,'left')
    nav.move(1,3.67,np.pi/2,.13)
    slide(-1.406)
    np.save(OUT/'aligned.npy',samples)

def thread_and_release():
    from insert_ring import trajectory
    for i,target in enumerate(trajectory(arm,samples[-1],robot.get_joint_positions()[0,ids])):
        carry(1 if i==0 else .55,target,.009,'left')
    carry(.55,target,.043,'left')
    pt=arm.fk(target)
    grab_move(.95,pt[:3,3]-.13*pt[:3,2],pt[:3,:3],.043,'left')
    carry(2,q[0,ids],.043,'left')
    assert abs(objects.get_world_poses()[0][1,2]-.8443)<.003
    np.save(OUT/'hung.npy',samples)
