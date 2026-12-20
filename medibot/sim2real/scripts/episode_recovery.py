"""Empty basket pickup and unloaded return with a separate grip force command."""
def preload(force):
    eff=np.zeros_like(q)
    eff[0,grip]=-force
    robot.set_joint_efforts(eff)

def home_to_basket():
    carry(1.15,arm.home,.039,'left')
    slide(-1.026)
    nav.move(1,3.79,np.pi/2,.1)

def new_return():
    resume(np.load(OUT/'empty.npy')[-1])
    run([(1,.486,-.149,.381,90,-5,.021),(.8,.531,-.149,.312,90,-5,.021),
         (.45,.531,-.149,.312,90,-5,0)])
    preload(17)
    run([(.95,.531,-.149,.427,90,-5,0)])
    carry(1,right.home,0)
    assert local()[0][0,2]>.27
    for args in [(1,3.25,np.pi/2,.45),(2,0),(0,-5.35,0,.75),(2,np.pi/2),(1,0,np.pi/2,.8),
                 (2,0),(0,9.155,0,.58),(2,np.pi/2),(1,2.36,np.pi/2,.6)]:
        nav.move(*args)
        assert local()[0][0,2]>.23
        np.save(OUT/'back2.npy',samples)
