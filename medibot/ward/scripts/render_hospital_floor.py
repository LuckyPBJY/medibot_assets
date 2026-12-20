"""Review the delivered floor in Isaac Sim; roof hidden only in a session layer."""
import os,json,math,hashlib
from pathlib import Path
os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'width':1280,'height':800,'extra_args':[
    '--/plugins/carb.tasking.plugin/threadCount=24','--/plugins/omni.tbb.globalcontrol/maxThreadCount=24']})
try:
    import omni.usd,omni.replicator.core as rep
    from pxr import Usd,UsdGeom,UsdLux,Gf
    import numpy as np,imageio.v2 as imageio
    R=Path(__file__).resolve().parents[1];O=R/'floor_output';P=R/'hospital_floor.usdc'
    source_hash=hashlib.sha256(P.read_bytes()).hexdigest();layout=json.loads((O/'layout.json').read_text())
    ctx=omni.usd.get_context();ctx.open_stage(str(P))
    for _ in range(20):app.update()
    while ctx.get_stage_loading_status()[2]>0:app.update()
    stage=ctx.get_stage();stage.SetEditTarget(stage.GetSessionLayer())
    UsdGeom.Imageable(stage.GetPrimAtPath(layout['ceiling_path'])).MakeInvisible()
    # Inspection fill light is temporary; the delivered building keeps its ceiling.
    fill=UsdLux.DomeLight.Define(stage,'/World/ReviewFill');fill.CreateIntensityAttr(350)
    camera=UsdGeom.Camera.Define(stage,'/World/FloorReviewCamera');camera.CreateHorizontalApertureAttr(36);camera.CreateVerticalApertureAttr(22.5);camera.CreateClippingRangeAttr(Gf.Vec2f(.03,150))
    op=UsdGeom.Xformable(camera).AddTransformOp();lens=camera.CreateFocalLengthAttr(24)
    product=rep.create.render_product(str(camera.GetPath()),(1280,800));annotator=rep.AnnotatorRegistry.get_annotator('rgb');annotator.attach([product])
    def frame(eye,target,focal=24,up=(0,0,1),warm=1):
        lens.Set(focal);op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye),Gf.Vec3d(*target),Gf.Vec3d(*up)).GetInverse())
        for _ in range(warm):rep.orchestrator.step(rt_subframes=3,delta_time=0,pause_timeline=True)
        rgb=annotator.get_data()[:,:,:3];assert rgb.shape==(800,1280,3);return rgb
    def local(room,p):
        a=math.radians(room['rotation_deg']);x,y,z=p
        return (room['center_xy_m'][0]+math.cos(a)*x-math.sin(a)*y,room['center_xy_m'][1]+math.sin(a)*x+math.cos(a)*y,z)
    stills={
        'overview':((24,-28,25),(2,0,.3),32,(0,0,1)),
        'topdown':((3.3,0,31),(3.3,0,0),31,(0,1,0)),
        'corridor':((-6.5,0,1.65),(7.2,0,1.3),22,(0,0,1)),
        'pharmacy':((6.1,0,4.6),(10.4,0,.5),22,(0,0,1)),
        'pharmacy_aisle':((7.7,0,1.7),(11.0,0,.7),22,(0,0,1)),
        'infusion_bottle':((8.75,2.40,.82),(8.65,2.81,.53),55,(0,0,1)),
        'pharmacy_surface':((9.05,1.85,1.15),(9.1,3,.56),28,(0,0,1))}
    for room in layout['rooms']:
        stills[room['path'].split('/')[-1].lower()]=(local(room,(2.4,-2.55,1.75)),local(room,(-.6,1.6,.7)),22,(0,0,1))
        stills[room['path'].split('/')[-1].lower()+'_patient']=(local(room,(.25,2.15,1.05)),local(room,(-.8,2.50,.53)),45,(0,0,1))
    for name,args in stills.items():
        imageio.imwrite(O/(name+'.png'),frame(*args,warm=4));print('FLOOR_STILL',name,flush=True)
    writer=imageio.get_writer(O/'floor_walkthrough.mp4',fps=12,codec='libx264',quality=8)
    count=0
    def segment(eye0,eye1,target0,target1,n=24,focal=24):
        global count
        for u in np.linspace(0,1,n):
            u=u*u*(3-2*u);eye=(1-u)*np.array(eye0)+u*np.array(eye1);target=(1-u)*np.array(target0)+u*np.array(target1)
            writer.append_data(frame(eye,target,focal));count+=1
    segment((24,-28,25),(23,-22,22),(2,0,.3),(2,0,.3),24,32)
    segment((-6.4,0,1.65),(5.8,0,1.65),(7,0,1.3),(11,0,1.3),24,22)
    for room in layout['rooms']:
        segment(local(room,(2.4,-2.55,1.75)),local(room,(1.6,-.7,1.55)),local(room,(-.6,1.6,.7)),local(room,(-.8,2.2,.5)),24,22)
    segment((6.1,0,4.6),(8.2,0,2.6),(10.4,0,.5),(11.5,0,.6),24,22)
    segment((8.5,1.6,1.2),(9.7,1.8,1.0),(9.1,3,.56),(9.1,3,.56),24,28)
    writer.close();annotator.detach();product.destroy()
    assert hashlib.sha256(P.read_bytes()).hexdigest()==source_hash
    report={'scene_sha256':source_hash,'rendered_in':'Isaac Sim 5.1','stills':list(stills),'frames':count,'fps':12,'resolution':[1280,800],
            'ceiling_hidden_for_cutaway_only':True,'session_edits_not_saved':True,'source_scene_unchanged':True}
    (O/'render_validation.json').write_text(json.dumps(report,indent=2)+'\n');print('HOSPITAL_FLOOR_RENDER_PASSED',count,flush=True)
except BaseException:
    import traceback,sys
    traceback.print_exc();sys.stdout.flush();sys.stderr.flush();os._exit(1)
finally:
    app.close()
