"""Actual PhysX floor continuity, all five doorways, walls and medicine stability.

Door probes are conservative boxes derived from the current assembled robot's
collision envelope. They test environment clearance, not robot navigation control.
All probes and physics stepping exist in memory; never save the test stage.
"""
import os,json,hashlib,sys,math
from pathlib import Path
os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'extra_args':['--/plugins/carb.tasking.plugin/threadCount=24','--/plugins/omni.tbb.globalcontrol/maxThreadCount=24']})
try:
    import numpy as np,carb,omni.usd
    from pxr import Usd,UsdGeom,UsdPhysics,PhysxSchema,Gf
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.prims import RigidPrim
    from omni.physx import get_physx_scene_query_interface
    from scipy.spatial.transform import Rotation
    R=Path(__file__).resolve().parents[1];O=R/'floor_output';P=R/'hospital_floor.usdc';sha=hashlib.sha256(P.read_bytes()).hexdigest()
    layout=json.loads((O/'layout.json').read_text());sys.path.insert(0,str(R.parent/'sim2real/src'))
    from medibot_lowlevel.model import Model
    model=Model();frames=model.fk({f'openarm_{s}_finger_joint{i}':.044 for s in ['left','right'] for i in [1,2]})
    data=json.loads((R.parent/'sim2real/generated/collision_bounds.json').read_text());assert data['physical_urdf_sha256']==hashlib.sha256(model.path.read_bytes()).hexdigest()
    points=[]
    for part in data['parts']:
        T=frames[part['link']]@np.array(part['origin']);points.extend(np.array(part['corners'])@T[:3,:3].T+T[:3,3])
    bounds=np.array([np.min(points,axis=0),np.max(points,axis=0)]);size=bounds[1]-bounds[0];offset=bounds.mean(0)
    probe_size=size+np.array([.04,.04,.02]);z=float(probe_size[2]/2+.025)
    ctx=omni.usd.get_context();ctx.open_stage(str(P))
    for _ in range(20):app.update()
    stage=ctx.get_stage();stage.SetEditTarget(stage.GetSessionLayer());probes=[]
    def probe(name,position,velocity=(0,0,0),floor=False,door=False,stop_axis=None,stop_limit=None):
        path='/World/FloorValidation/'+name
        if door:
            shape=UsdGeom.Cube.Define(stage,path);shape.CreateSizeAttr(1)
            xf=UsdGeom.Xformable(shape);xf.AddTranslateOp().Set(Gf.Vec3d(*position));xf.AddScaleOp().Set(Gf.Vec3f(*probe_size))
        else:
            shape=UsdGeom.Sphere.Define(stage,path);shape.CreateRadiusAttr(.025 if floor else .05);UsdGeom.Xformable(shape).AddTranslateOp().Set(Gf.Vec3d(*position))
        prim=shape.GetPrim();UsdPhysics.CollisionAPI.Apply(prim);UsdPhysics.RigidBodyAPI.Apply(prim);UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(80 if door else .05)
        rb=PhysxSchema.PhysxRigidBodyAPI.Apply(prim);rb.CreateDisableGravityAttr(not floor);rb.CreateEnableCCDAttr(True)
        collision=PhysxSchema.PhysxCollisionAPI.Apply(prim);collision.CreateContactOffsetAttr(.0005);collision.CreateRestOffsetAttr(0)
        probes.append({'path':path,'name':name,'initial':position,'velocity':velocity,'floor':floor,'door':door,'stop_axis':stop_axis,'stop_limit':stop_limit})
    floor_xy=[(x,0.8) for x in [-6,-4,-2,0,2,4,6]]+[(r['center_xy_m'][0],math.copysign(2.5,r['center_xy_m'][1])) for r in layout['rooms']]+[(9,.8),(10.5,.8),(12,.8)]
    for i,(x,y) in enumerate(floor_xy):probe('Drop_'+str(i),(x,y,.15),floor=True)
    probe('RollingFloorJoint',(6.85,.4,.025),(1.,0,0),floor=True)
    impacts=[('NorthWall',(-4,7.45,1.25),(0,1.5,0),1,7.85),('SouthWall',(-4,-7.45,1.25),(0,-1.5,0),1,-7.85),
             ('NorthPartition',(-.5,5,1.25),(1.5,0,0),0,-.15),('SouthPartition',(-.5,-5,1.25),(1.5,0,0),0,-.15),
             ('WestHall',(-6.5,0,1.25),(-1.5,0,0),0,-6.85),('PharmacyEast',(13.1,0,1.25),(1.5,0,0),0,13.55),
             ('PharmacyNorth',(12.5,2.85,1.25),(0,1.5,0),1,3.25),('PharmacySouth',(12.5,-2.85,1.25),(0,-1.5,0),1,-3.25),
             ('Ceiling',(0,0,2.6),(0,0,1.5),2,3.05)]
    for name,pos,velocity,axis,limit in impacts:probe(name,pos,velocity,stop_axis=axis,stop_limit=limit)
    for room in layout['rooms']:
        x=room['door_center_xy_m'][0];side=1 if room['center_xy_m'][1]>0 else -1
        probe('Door_'+room['path'].split('/')[-1],(x+offset[0],side*.35,z),(0,side,0),door=True)
    probe('Door_Pharmacy',(6.25,offset[1],z),(1,0,0),door=True)
    sim=SimulationContext(physics_dt=1/240,rendering_dt=1/60,stage_units_in_meters=1,physics_prim_path='/World/PhysicsScene',backend='numpy',device='cpu')
    view=RigidPrim([p['path'] for p in probes],name='floor_validation_probes',reset_xform_properties=False)
    stock_paths=[p['path'] for p in layout['pharmacy']['stock']];meds=RigidPrim(stock_paths,name='floor_medicine_validation',reset_xform_properties=False)
    sim.initialize_physics();sim.play();view.initialize();meds.initialize();query=get_physx_scene_query_interface()
    med_start,med_start_q=meds.get_world_poses();med_start=np.array(med_start);med_start_q=np.array(med_start_q)
    by_path={p['path']:p for p in probes};view.set_linear_velocities(np.array([by_path[p]['velocity'] for p in view.prim_paths],dtype=np.float32))
    floor_misses=[];floor_samples=0
    for x in np.arange(-7.1,13.71,.20):
        for y in np.arange(-8.,8.01,.20):
            if x>7.2 and abs(y)>3.4:continue
            found=[]
            def ray_hit(h):
                found.append(str(h.collision) if hasattr(h,'collision') else str(h.get('collision','')));return True
            query.raycast_all(carb.Float3(float(x),float(y),.01),carb.Float3(0,0,-1),.04,ray_hit)
            floor_samples+=1
            if '/World/Structure/Floor' not in found:floor_misses.append([float(x),float(y)])
    blocked=[];sweep_count=0
    def clearance(root_xy,yaw=0,label='corridor'):
        global sweep_count
        rot=Rotation.from_euler('z',yaw,degrees=True);center=np.r_[root_xy,z]+rot.apply(np.r_[offset[:2],0]);hits=[]
        def hit(h):
            path=str(h.collision)
            if not path.startswith('/World/FloorValidation') and path!='/World/Structure/Floor':hits.append(path)
            return True
        q=rot.as_quat();query.overlap_box(carb.Float3(*map(float,probe_size/2)),carb.Float3(*map(float,center)),carb.Float4(*map(float,q)),hit,False)
        sweep_count+=1
        if hits:blocked.append({'label':label,'root_xy_m':list(map(float,root_xy)),'hits':sorted(set(hits))})
    for x in np.linspace(-6.5,6.35,150):clearance((x,0))
    for room in layout['rooms']:
        side=1 if room['center_xy_m'][1]>0 else -1
        for y in np.linspace(.3,2.5,45):clearance((room['door_center_xy_m'][0],side*y),label=room['path'])
    for x in np.linspace(6.3,8.5,45):clearance((x,0),label='pharmacy_entry')
    for cab in layout['pharmacy']['cabinets']:
        side=1 if cab['center_xy_m'][1]>0 else -1;clearance((cab['center_xy_m'][0],side*2.32),90*side,label=cab['path']+'_parking')
    trace=[]
    for step in range(480):
        sim.step(render=False)
        if step%8==0:trace.append(np.array(view.get_world_poses()[0]))
    final,_=view.get_world_poses();final=np.array(final);probe_results=[]
    for path,pos in zip(view.prim_paths,final):
        item=by_path[path];name=item['name']
        if item['door']:
            if name=='Door_Pharmacy':passed=pos[0]>8.
            else:passed=abs(pos[1])>2.15
        elif item['floor']:passed=abs(float(pos[2])-.025)<.003 and (name!='RollingFloorJoint' or pos[0]>7.5)
        else:
            axis=item['stop_axis'];limit=item['stop_limit'];direction=item['velocity'][axis]
            passed=pos[axis]<=limit+.015 if direction>0 else pos[axis]>=limit-.015
        probe_results.append({**item,'final_position_m':pos.tolist(),'passed':bool(passed)})
    end,quats=meds.get_world_poses();end=np.array(end);quats=np.array(quats);delta=end-med_start
    from scipy.spatial.transform import Rotation
    initial_axes={path:Rotation.from_quat(q[[1,2,3,0]]).as_matrix()[:,2] for path,q in zip(meds.prim_paths,med_start_q)}
    # Heading/pitch matter; axial roll of a horizontal cylindrical bottle is free.
    tilt=np.array([np.arccos(np.clip(np.dot(Rotation.from_quat(q[[1,2,3,0]]).as_matrix()[:,2],initial_axes[path]),-1,1)) for q,path in zip(quats,meds.prim_paths)])
    medicines=[]
    for index,path in enumerate(meds.prim_paths):
        bottom=.5006+float(delta[index,2]);drift=float(np.linalg.norm(delta[index,:2]));angle=float(tilt[index])
        medicines.append({'path':path,'estimated_bottom_m':bottom,'xy_drift_m':drift,'tilt_rad':angle,'passed':bool(abs(bottom-.5)<.003 and drift<.005 and angle<.05)})
    checks={'floor_query_no_gaps':not floor_misses,'all_dynamic_probe_contacts_passed':all(p['passed'] for p in probe_results),
            'current_robot_envelope_has_clear_routes_and_parking':not blocked,'all_medicines_stay_supported':len(medicines)==len(stock_paths) and all(m['passed'] for m in medicines)}
    report={'passed':bool(all(checks.values())),'scene_sha256':sha,'checks':checks,'physics_steps':480,'dt_s':1/240,'floor_query_samples':floor_samples,'floor_query_misses':floor_misses,
            'robot_urdf_sha256':hashlib.sha256(model.path.read_bytes()).hexdigest(),'robot_zero_pose_collision_bounds_m':bounds.tolist(),'probe_box_size_m':probe_size.tolist(),'robot_clearance_samples':sweep_count,'blocked_robot_envelopes':blocked,
            'dynamic_probes':probe_results,'medicines':medicines,'scope':'Real PhysX environment contacts and conservative robot envelope passage; not autonomous navigation or pharmacy grasp execution.'}
    (O/'physics_validation.json').write_text(json.dumps(report,indent=2)+'\n');assert hashlib.sha256(P.read_bytes()).hexdigest()==sha
    print('HOSPITAL_FLOOR_PHYSICS',json.dumps(checks),flush=True);assert report['passed'],checks
    sim.stop()
except BaseException:
    import traceback,sys
    traceback.print_exc();sys.stdout.flush();sys.stderr.flush();os._exit(1)
finally:
    app.close()
