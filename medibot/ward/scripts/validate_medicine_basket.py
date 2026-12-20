"""Render reconstructed basket and drop actual pharmacy medicines into it."""
import os,json,hashlib,math
from pathlib import Path
os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'width':1280,'height':800,'extra_args':['--/plugins/carb.tasking.plugin/threadCount=24','--/plugins/omni.tbb.globalcontrol/maxThreadCount=24']})
try:
    import numpy as np,imageio.v2 as imageio,omni.usd,omni.replicator.core as rep
    from pxr import Usd,UsdGeom,UsdPhysics,UsdLux,Gf
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.prims import RigidPrim
    from omni.physx import get_physx_scene_query_interface
    R=Path(__file__).resolve().parents[2];D=R/'assets/medicine_basket';O=R/'analysis/medicine_basket';O.mkdir(parents=True,exist_ok=True);P=R/'ward/hospital_floor.usdc';A=D/'medicine_basket.usdc'
    sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest();floor_sha=sha(P);asset_sha=sha(A)
    ctx=omni.usd.get_context();ctx.open_stage(str(P))
    for _ in range(20):app.update()
    while ctx.get_stage_loading_status()[2]>0:app.update()
    stage=ctx.get_stage();stage.SetEditTarget(stage.GetSessionLayer());UsdGeom.Imageable(stage.GetPrimAtPath('/World/Structure/Ceiling')).MakeInvisible()
    basket=stage.DefinePrim('/World/MedicineBasket','Xform');basket.GetReferences().AddReference(str(A),'/MedicineBasket');UsdGeom.Xformable(basket).AddTranslateOp().Set(Gf.Vec3d(0,0,.001))
    fill=UsdLux.DomeLight.Define(stage,'/World/BasketReviewFill');fill.CreateIntensityAttr(650)
    cam=UsdGeom.Camera.Define(stage,'/World/BasketReviewCamera');cam.CreateHorizontalApertureAttr(36);cam.CreateVerticalApertureAttr(22.5);cam.CreateFocalLengthAttr(48);cam.CreateClippingRangeAttr(Gf.Vec2f(.005,100));op=UsdGeom.Xformable(cam).AddTransformOp()
    product=rep.create.render_product(str(cam.GetPath()),(1280,800));rgb=rep.AnnotatorRegistry.get_annotator('rgb');rgb.attach([product])
    def frame(eye,target,warm=2):
        op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye),Gf.Vec3d(*target),Gf.Vec3d(0,0,1)).GetInverse())
        for _ in range(warm):rep.orchestrator.step(rt_subframes=3,delta_time=0,pause_timeline=False)
        return rgb.get_data()[:,:,:3]
    imageio.imwrite(O/'preview.png',frame((.34,-.42,.46),(0,0,.075),4))
    imageio.imwrite(O/'reference_view.png',frame((.40,-.20,.55),(0,0,.070),4))
    imageio.imwrite(O/'side_view.png',frame((.10,.52,.20),(0,0,.075),4))
    imageio.imwrite(O/'top_view.png',frame((.08,-.08,.61),(0,0,.07),4))
    cache=UsdGeom.BBoxCache(0,['default','render']);layout=json.loads((R/'ward/floor_output/layout.json').read_text());stock=layout['pharmacy']['stock']
    # Use the actual finalized pharmacy assets, including their true collisions.
    cartons=sorted([s for s in stock if s['type']=='carton'],key=lambda s:cache.ComputeWorldBound(stage.GetPrimAtPath(s['path'])).ComputeAlignedBox().GetSize()[1])[:2]
    bottle=next(s for s in stock if s['type']=='bottle');selected=[bottle,*cartons];ys=[.01,-.018,.018]
    from build_hospital_floor import set_matrix,matrix
    for item,y in zip(selected,ys):
        body=stage.GetPrimAtPath(item['path']);parent=body.GetParent();b=cache.ComputeWorldBound(body).ComputeAlignedBox();center=np.array(b.GetMidpoint());size=np.array(b.GetSize());original=np.array(UsdGeom.XformCache().GetLocalToWorldTransform(parent)).T
        if item['type']=='bottle':
            pose=np.eye(4);pose[:3,:3]=np.diag([1,-1,-1]);pose[:3,3]=[.05,.01,.0895]
            set_matrix(parent,pose@np.linalg.inv(np.array(UsdGeom.Xformable(body).GetLocalTransformation()).T))
        else:
            target=np.array([-.025,y,.018+size[2]/2]);set_matrix(parent,matrix(target,90)@matrix(-center)@original)
    view=RigidPrim(['/World/MedicineBasket',*[s['path'] for s in selected]],name='basket_load_test',reset_xform_properties=False)
    sim=SimulationContext(physics_dt=1/240,rendering_dt=1/60,stage_units_in_meters=1,physics_prim_path='/World/PhysicsScene',backend='numpy',device='cpu');sim.initialize_physics();sim.play();view.initialize()
    sim.step(render=False)  # Publish newly added dynamic shapes to scene queries.
    query=get_physx_scene_query_interface()
    # A ray through the loading opening must reach the basket floor, not a lid.
    def basket_ray(origin,direction,distance):
        hits=[]
        def collect(hit):
            if str(hit.collision).startswith('/World/MedicineBasket/'):
                hits.append((float(hit.distance),str(hit.collision)))
            return True
        query.raycast_all(origin,direction,distance,collect)
        return sorted(hits)
    opening_hits=basket_ray((.04,0,.21),(0,0,-1),.3)
    center_hits=basket_ray((0,0,.21),(0,0,-1),.3)
    floor_hit=bool(opening_hits and opening_hits[0][1].endswith('/Floor'))
    center_open=bool(center_hits and center_hits[0][1].endswith('/Floor'))
    handle_hit=query.raycast_closest((0,-.085,.135),(0,1,0),.05)
    handle_open=not handle_hit['hit']
    writer=imageio.get_writer(O/'loading_test.mp4',fps=12,codec='libx264',quality=8,macro_block_size=1);trace=[]
    for step in range(1200):
        sim.step(render=False)
        if step%20==0:
            positions,quats=view.get_world_poses();trace.append({'t_s':(step+1)/240,'positions':np.array(positions).tolist()})
            writer.append_data(frame((.36,-.46,.31),(0,0,.08),1))
    writer.close();imageio.imwrite(O/'loaded.png',frame((.30,-.38,.39),(0,0,.065),3))
    positions,quats=view.get_world_poses();positions=np.array(positions);by_path=dict(zip(view.prim_paths,positions));base=by_path['/World/MedicineBasket'];loaded=[]
    for item in selected:
        p=by_path[item['path']];relative=p-base
        loaded.append({'path':item['path'],'type':item['type'],'position_m':p.tolist(),'relative_to_basket_m':relative.tolist(),'retained':bool(abs(relative[0])<.09 and abs(relative[1])<.06 and .004<relative[2]<.11)})
    from scipy.spatial.transform import Rotation
    q=np.array(quats[view.prim_paths.index('/World/MedicineBasket')]);axis=Rotation.from_quat(q[[1,2,3,0]]).as_matrix()[:,2]
    model=json.loads((D/'model.json').read_text());checks={'dimensions_exact':np.allclose(np.subtract(*np.array(model['bounds_m'])[::-1]),[.19,.13,.16],atol=1e-6),'basket_remains_upright':axis[2]>.999,'basket_stays_on_floor':abs(base[2])<.003,'open_loading_space':floor_hit,'open_handle_space':handle_open,'basket_center_not_bridged_by_handle':center_open,'actual_cartons_and_infusion_bottle_retained':all(x['retained'] for x in loaded),'single_basket_rigid_body':sum(p.HasAPI(UsdPhysics.RigidBodyAPI) for p in Usd.PrimRange(basket))==1,'source_floor_unchanged':floor_sha==sha(P),'asset_unchanged':asset_sha==sha(A)}
    result={'passed':bool(all(checks.values())),'checks':{k:bool(v) for k,v in checks.items()},'basket_asset_sha256':asset_sha,'source_floor_sha256':floor_sha,'physics_steps':1200,'dt_s':1/240,'loaded_medicines':loaded,'basket_final_position_m':base.tolist(),'opening_ray_hits':opening_hits,'center_ray_hits':center_hits,'trace':trace,'scope':'Open basket geometry and gravity loading of actual pharmacy medicines; no robot carry/grasp executed.'}
    (O/'validation.json').write_text(json.dumps(result,indent=2)+'\n');print('BASKET_VALIDATION',json.dumps(result['checks']),flush=True);assert result['passed']
except BaseException:
    import traceback,sys
    traceback.print_exc();sys.stdout.flush();sys.stderr.flush();os._exit(1)
finally:app.close()
