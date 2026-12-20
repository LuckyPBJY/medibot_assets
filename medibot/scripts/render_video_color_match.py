"""Render the actual URDF's authored materials for review, without teleoperation."""
import os,math,json
from pathlib import Path
os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'width':960,'height':960,'extra_args':[
    '--/plugins/carb.tasking.plugin/threadCount=24','--/plugins/omni.tbb.globalcontrol/maxThreadCount=24']})
try:
    from isaacsim.core.utils.extensions import enable_extension
    enable_extension('isaacsim.asset.importer.urdf')
    import omni.kit.commands,omni.usd,omni.replicator.core as rep
    from isaacsim.core.api import World
    from pxr import UsdGeom,UsdLux,Gf
    import numpy as np,imageio.v2 as imageio
    R=Path(__file__).resolve().parents[1];O=R/'analysis/materials/video_color_match';O.mkdir(parents=True,exist_ok=True)
    world=World();world.scene.add_default_ground_plane(z_position=-.32037479285)
    ok,c=omni.kit.commands.execute('URDFCreateImportConfig');assert ok
    c.merge_fixed_joints=True;c.fix_base=True;c.create_physics_scene=False;c.import_inertia_tensor=True;c.distance_scale=1;c.convex_decomp=False;c.parse_mimic=True
    ok,path=omni.kit.commands.execute('URDFParseAndImportFile',urdf_path=str(R/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf'),import_config=c,dest_path='');assert ok
    stage=omni.usd.get_context().get_stage()
    UsdGeom.XformCommonAPI(stage.GetPrimAtPath(path)).SetTranslate(Gf.Vec3d(0,0,0))
    dome=UsdLux.DomeLight.Define(stage,'/ColorReviewDome');dome.CreateIntensityAttr(1000);dome.CreateColorAttr(Gf.Vec3f(1,1,1))
    light=UsdLux.DistantLight.Define(stage,'/ColorReviewKey');light.CreateIntensityAttr(1800);light.CreateAngleAttr(12)
    UsdGeom.XformCommonAPI(light).SetRotate(Gf.Vec3f(320,25,20))
    camera=UsdGeom.Camera.Define(stage,'/ColorReviewCamera');camera.CreateFocalLengthAttr(42)
    camera.CreateHorizontalApertureAttr(36);camera.CreateVerticalApertureAttr(36);camera.CreateClippingRangeAttr(Gf.Vec2f(.01,100))
    camera_xf=UsdGeom.Xformable(camera);op=camera_xf.AddTransformOp()
    product=rep.create.render_product(str(camera.GetPath()),(960,960))
    annotator=rep.AnnotatorRegistry.get_annotator('rgb');annotator.attach([product])
    def render(eye,target=(0,0,.45)):
        op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye),Gf.Vec3d(*target),Gf.Vec3d(0,0,1)).GetInverse())
        rep.orchestrator.step(rt_subframes=4,delta_time=0,pause_timeline=False)
        return annotator.get_data()[:,:,:3]
    for _ in range(8):app.update()
    for name,eye in [('front',(1.6,-1.9,1.35)),('rear',(-1.6,1.9,1.35)),('chassis',(.85,-.9,.5))]:
        frame=render(eye,(0,0,.1) if name=='chassis' else (0,0,.45))
        for _ in range(3):frame=render(eye,(0,0,.1) if name=='chassis' else (0,0,.45))
        assert frame.shape==(960,960,3);imageio.imwrite(O/(name+'.png'),frame)
    for _ in range(4):frame=render((.62,-.48,1.36),(.246,0,1.122))
    imageio.imwrite(O/'d435i_silver.png',frame)
    for _ in range(4):frame=render((.70,-.62,.48),(.21,-.15,.20))
    imageio.imwrite(O/'gripper_bracket.png',frame)
    for side,y in [('left',.65),('right',-.65)]:
        for _ in range(4):frame=render((.60,y,.95),(.21,0,.70))
        imageio.imwrite(O/('shoulder_'+side+'.png'),frame)
    for _ in range(4):frame=render((.65,-.70,.50),(.10,0,.035))
    imageio.imwrite(O/'base_plate_and_rails.png',frame)
    writer=imageio.get_writer(O/'robot_color_orbit.mp4',fps=12,codec='libx264',quality=8)
    for i in range(96):
        angle=-.85+2*math.pi*i/96;writer.append_data(render((2.3*math.cos(angle),2.3*math.sin(angle),1.35)))
    writer.close();annotator.detach();product.destroy()
    (O/'render_validation.json').write_text(json.dumps({'urdf_import_passed':True,'preview_images':['front.png','rear.png','chassis.png','d435i_silver.png','gripper_bracket.png','shoulder_left.png','shoulder_right.png','base_plate_and_rails.png'],'video':'robot_color_orbit.mp4','frames':96,'scope':'Static URDF appearance orbit; no control or grasp re-test.'},indent=2))
    print('VIDEO_COLOR_RENDER_PASSED',O,flush=True)
except BaseException:
    import traceback,sys
    traceback.print_exc();sys.stdout.flush();sys.stderr.flush()
    os._exit(1)
finally:
    app.close()
