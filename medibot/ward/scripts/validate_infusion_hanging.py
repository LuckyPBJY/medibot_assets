"""Passive gravity/contact test of integral ring on the existing free IV hook.

No joints, attractors or pose updates after physics starts. Session-only clone.
"""
import os,json,hashlib
from pathlib import Path
os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'width':1280,'height':800,'extra_args':['--/plugins/carb.tasking.plugin/threadCount=24','--/plugins/omni.tbb.globalcontrol/maxThreadCount=24']})
try:
    import omni.usd,omni.replicator.core as rep,numpy as np,imageio.v2 as imageio,trimesh
    from pxr import UsdGeom,UsdLux,Gf,UsdPhysics
    from scipy.spatial.transform import Rotation
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.prims import RigidPrim
    R=Path(__file__).resolve().parents[1];O=R/'floor_output';P=R/'hospital_floor.usdc';A=R/'assets/infusion_bottle/infusion_bottle.usdc'
    sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
    scene_sha=sha(P);asset_sha=sha(A)
    ctx=omni.usd.get_context();ctx.open_stage(str(P))
    for _ in range(20):app.update()
    while ctx.get_stage_loading_status()[2]>0:app.update()
    stage=ctx.get_stage();stage.SetEditTarget(stage.GetSessionLayer())
    UsdGeom.Imageable(stage.GetPrimAtPath('/World/Structure/Ceiling')).MakeInvisible()
    ward=np.array(UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath('/World/Ward_01'))).T
    from hospital_floor_contact_geometry import ring_hook_gap
    rooms=[f'/World/Ward_{i:02d}' for i in range(1,5)]
    paths=[r+'/ActiveInfusionBottle' for r in rooms]
    path=paths[0];prim=stage.GetPrimAtPath(path)
    pose=np.array(UsdGeom.XformCache().GetLocalToWorldTransform(prim)).T
    initial_poses={p:np.array(UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(p))).T for p in paths}
    initial_gaps={r:ring_hook_gap(stage,r) for r in rooms}
    fill=UsdLux.DomeLight.Define(stage,'/World/HangReviewFill');fill.CreateIntensityAttr(500)
    cam=UsdGeom.Camera.Define(stage,'/World/HangReviewCamera');cam.CreateHorizontalApertureAttr(36);cam.CreateVerticalApertureAttr(22.5);cam.CreateFocalLengthAttr(55);cam.CreateClippingRangeAttr(Gf.Vec2f(.01,100))
    eye=ward@np.array([.35,1.25,1.10,1]);target=ward@np.array([-.15,1.94,.87,1]);UsdGeom.Xformable(cam).AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye[:3]),Gf.Vec3d(*target[:3]),Gf.Vec3d(0,0,1)).GetInverse())
    product=rep.create.render_product(str(cam.GetPath()),(1280,800));rgb=rep.AnnotatorRegistry.get_annotator('rgb');rgb.attach([product])
    sim=SimulationContext(physics_dt=1/240,rendering_dt=1/60,stage_units_in_meters=1,physics_prim_path='/World/PhysicsScene',backend='numpy',device='cpu')
    bottle=RigidPrim(paths,name='integral_ring_hanging',reset_xform_properties=False);sim.initialize_physics();sim.play();bottle.initialize()
    active_trace={p:[] for p in paths}
    writer=imageio.get_writer(O/'infusion_hanging.mp4',fps=12,codec='libx264',quality=8,macro_block_size=1);trace=[];last=None
    for step in range(1920):
        sim.step(render=False)
        if step%20==0:
            positions,quaternions=bottle.get_world_poses()
            for active_path,position,quaternion in zip(bottle.prim_paths,positions,quaternions):
                active_trace[active_path].append({'position_m':np.array(position).tolist(),'quat_wxyz':np.array(quaternion).tolist()})
            p=np.array(positions[0]);q=np.array(quaternions[0]);axis=Rotation.from_quat(q[[1,2,3,0]]).as_matrix()[:,2];trace.append({'t_s':(step+1)/240,'position_m':p.tolist(),'head_axis':axis.tolist()})
            rep.orchestrator.step(rt_subframes=2,delta_time=0,pause_timeline=False);last=rgb.get_data()[:,:,:3];writer.append_data(last)
    writer.close();imageio.imwrite(O/'infusion_hanging.png',last)
    late=trace[-24:];heights=np.array([x['position_m'][2] for x in late]);xy=np.array([x['position_m'][:2] for x in late]);head=np.array([x['head_axis'][2] for x in late])
    mesh=trimesh.load(R/'assets/infusion_bottle/integral_body.stl',force='mesh')
    checks={'one_watertight_connected_body_and_ring':bool(mesh.is_watertight and mesh.body_count==1 and mesh.euler_number==0),
            'remains_hanging_under_gravity':bool(np.all((heights>.81)&(heights<.87))),
            'head_points_down':bool(np.all(head<-.9)),
            'settled_height':bool(np.ptp(heights)<.003),
            'stays_at_existing_hook':bool(np.max(np.linalg.norm(xy-pose[:2,3],axis=1))<.025),
            'scene_and_asset_not_modified':sha(P)==scene_sha and sha(A)==asset_sha}
    active_results=[]
    for active_path,records in active_trace.items():
        r=active_path.rsplit('/',1)[0];final=records[-1];body_pose=np.eye(4);q=np.array(final['quat_wxyz']);body_pose[:3,:3]=Rotation.from_quat(q[[1,2,3,0]]).as_matrix();body_pose[:3,3]=final['position_m']
        gap=ring_hook_gap(stage,r,body_pose);tail=records[-24:];heights_all=np.array([x['position_m'][2] for x in tail]);drift=np.linalg.norm(body_pose[:2,3]-initial_poses[active_path][:2,3])
        passed=initial_gaps[r]>=-1e-6 and gap>=-.0005 and np.all((heights_all>.83)&(heights_all<.86)) and np.ptp(heights_all)<.003 and drift<.015 and body_pose[2,2]<-.95
        active_results.append({'path':active_path,'initial_ring_hook_surface_gap_m':initial_gaps[r],'final_ring_hook_surface_gap_m':gap,'final_position_m':final['position_m'],'xy_drift_m':float(drift),'passed':bool(passed)})
    checks['all_four_active_bottles_stable_without_significant_hook_penetration']=len(active_results)==4 and all(x['passed'] for x in active_results)
    data={'passed':all(checks.values()),'scene_sha256':scene_sha,'asset_sha256':asset_sha,'checks':checks,'ring_outer_diameter_m':.044,'ring_inner_diameter_m':.034,'hook_tube_diameter_m':.012,'physics_steps':1920,'dt_s':1/240,'trace':trace,'active_bottles':active_results,'scope':'Passive physical hanging only; no joints, attraction, robot grasp or autonomous insertion.'}
    (O/'infusion_hanging_validation.json').write_text(json.dumps(data,indent=2)+'\n');print('INFUSION_HANGING_VALIDATION',json.dumps(checks),flush=True);assert data['passed']
except BaseException:
    import traceback,sys
    traceback.print_exc();sys.stdout.flush();sys.stderr.flush();os._exit(1)
finally:app.close()
