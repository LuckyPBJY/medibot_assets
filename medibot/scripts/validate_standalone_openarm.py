"""Validate the OpenArm model in an isolated bundle with only project-local dependencies."""
from pathlib import Path
import tempfile,shutil,json,hashlib,xml.etree.ElementTree as ET,os
R=Path(__file__).resolve().parents[1];O=R/'analysis/openarm_replacement';bundle=Path(tempfile.mkdtemp(prefix='openarm_independent_'));(bundle/'urdf').mkdir();P=R/'assets/urdf/openarm_moveit_bimanual.urdf';local=bundle/'urdf'/P.name;shutil.copy2(P,local);shutil.copytree(R/'assets/openarm_description',bundle/'openarm_description')
refs=[]
for mesh in ET.parse(local).getroot().iter('mesh'):
 ref=(local.parent/mesh.get('filename')).resolve();assert ref.exists() and ref.is_relative_to(bundle);assert not ref.is_symlink();refs.append(str(ref.relative_to(bundle)))
os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'renderer':'RayTracedLighting','width':1200,'height':1000})
from isaacsim.core.utils.extensions import enable_extension
enable_extension('isaacsim.asset.importer.urdf')
import omni.kit.commands,omni.usd
import omni.replicator.core as rep
from pxr import UsdGeom,UsdPhysics,UsdLux,Gf
ctx=omni.usd.get_context();ctx.new_stage();stage=ctx.get_stage();UsdGeom.SetStageMetersPerUnit(stage,1);UsdGeom.SetStageUpAxis(stage,'Z');ok,cfg=omni.kit.commands.execute('URDFCreateImportConfig');assert ok;cfg.merge_fixed_joints=False;cfg.fix_base=False;cfg.create_physics_scene=False;cfg.import_inertia_tensor=True
ok,path=omni.kit.commands.execute('URDFParseAndImportFile',urdf_path=str(local),import_config=cfg,dest_path='');assert ok
for _ in range(20):app.update()
for p in stage.Traverse():
 if p.HasAPI(UsdPhysics.RigidBodyAPI):UsdPhysics.RigidBodyAPI(p).CreateRigidBodyEnabledAttr(False)
names={p.GetName() for p in stage.Traverse()};assert 'base_link' in names and 'openarm_body_link0' in names and 'openarm_left_hand' in names
cam=UsdGeom.Camera.Define(stage,'/PreviewCamera');cam.CreateFocalLengthAttr(40);cam.CreateHorizontalApertureAttr(36);cam.CreateVerticalApertureAttr(30);cam.CreateClippingRangeAttr(Gf.Vec2f(.01,100));UsdGeom.Xformable(cam).AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(1.0,-1.3,.85),Gf.Vec3d(0,0,.39),Gf.Vec3d(0,0,1)).GetInverse())
light=UsdLux.DomeLight.Define(stage,'/Dome');light.CreateIntensityAttr(900);floor=UsdGeom.Cube.Define(stage,'/Floor');floor.CreateSizeAttr(1);xf=UsdGeom.Xformable(floor);xf.AddTranslateOp().Set((0,0,-.02));xf.AddScaleOp().Set((3,3,.04));floor.CreateDisplayColorAttr([Gf.Vec3f(.20,.23,.27)])
rp=rep.create.render_product('/PreviewCamera',(1200,1000));writer=rep.WriterRegistry.get('BasicWriter');writer.initialize(output_dir=str(O/'standalone_preview'),rgb=True);writer.attach([rp]);rep.orchestrator.step(rt_subframes=10);rep.orchestrator.wait_until_complete();writer.detach();rp.destroy()
report={'all_passed':True,'standalone_urdf':str(P),'sha256':hashlib.sha256(P.read_bytes()).hexdigest(),'isolated_bundle_import':True,'mesh_references':sorted(set(refs)),'mesh_references_count':len(refs),'all_dependencies_relative_within_bundle':True,'base_link_preserved':True,'rendered_preview':'standalone_preview/rgb_0000.png','scope':'URDF loading and static visual validation, not a complete MoveIt/controller configuration'};(O/'standalone_validation.json').write_text(json.dumps(report,indent=2));print('ISOLATED_OPENARM_IMPORT_PASSED',flush=True);app.close();shutil.rmtree(bundle)
