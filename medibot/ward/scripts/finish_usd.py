"""Author static collision surfaces, scene metadata and check USD portability."""
from pxr import Usd,UsdGeom,UsdPhysics,UsdLux,UsdShade,Sdf,Gf
from pathlib import Path
import json
ROOT=Path(__file__).resolve().parents[1];P=ROOT/'standard_patient_ward.usdc'
s=Usd.Stage.Open(str(P));UsdGeom.SetStageUpAxis(s,UsdGeom.Tokens.z);UsdGeom.SetStageMetersPerUnit(s,1)
scene=UsdPhysics.Scene.Define(s,'/World/PhysicsScene');scene.CreateGravityDirectionAttr((0,0,-1));scene.CreateGravityMagnitudeAttr(9.81)
n=0
for pr in s.Traverse():
 if pr.IsA(UsdGeom.Mesh):
  pr.RemoveAPI(UsdPhysics.MeshCollisionAPI);pr.RemoveAPI(UsdPhysics.CollisionAPI)
  name=str(pr.GetPath())
  # Everything is static: rigid bodies are deliberately not applied to props/patient.
  if not any(k in name for k in ['Patient_','Blanket','blanket','Curtain','curtain','label','Label','_type','_text','Clock_','Monitor_waveform','Infusion_line','IV_bottle_solution','IV_bottle_hanger','IV_curved_hook']):
   UsdPhysics.CollisionAPI.Apply(pr);UsdPhysics.MeshCollisionAPI.Apply(pr).CreateApproximationAttr('none');n+=1
# Match brightness in RTX, whose photometric light inputs differ from Blender's radiometric watts.
for pr in s.Traverse():
 if pr.IsA(UsdLux.RectLight):
  light=UsdLux.RectLight(pr)
  light.CreateIntensityAttr().Set(22000.0 if 'Ceiling' in str(pr.GetPath()) else 18000.0)
  light.CreateNormalizeAttr().Set(True)
 if pr.IsA(UsdLux.DiskLight):
  UsdLux.DiskLight(pr).CreateIntensityAttr().Set(90.0)
 if pr.IsA(UsdGeom.Camera):
  c=UsdGeom.Camera(pr)
  # Preserve FOV while avoiding RTX's minimum focal-length clamp on sub-unit values.
  if c.GetFocalLengthAttr().Get()<1.0:
   for attr in [c.GetFocalLengthAttr(),c.GetHorizontalApertureAttr(),c.GetVerticalApertureAttr()]:attr.Set(attr.Get()*100)
# Portable glass fallback: explicit opacity is understood by RTX's PreviewSurface adapter.
for name,opacity in [('Clear_medical_bottle',.20),('Window_glazing',.08)]:
 pr=s.GetPrimAtPath('/World/_materials/'+name+'/Principled_BSDF')
 if pr:
  sh=UsdShade.Shader(pr)
  sh.CreateInput('opacity',Sdf.ValueTypeNames.Float).Set(opacity)
  sh.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.74,.87,.91))
  sh.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.12)
  sh.CreateInput('metallic',Sdf.ValueTypeNames.Float).Set(0)
# Store initial view for Isaac Sim without changing the authored inspection cameras.
l=s.GetRootLayer();data=l.customLayerData;data['cameraSettings']={'Perspective':{'position':__import__('pxr').Gf.Vec3d(2.77,-2.6,1.95),'target':__import__('pxr').Gf.Vec3d(-.65,1.45,.68)},'boundCamera':'/World/_01_room/_01_room'}
l.customLayerData=data;l.Save()
missing=[];absolute=[];asset_count=0
for pr in s.Traverse():
 for a in pr.GetAttributes():
  v=a.Get()
  if isinstance(v,Sdf.AssetPath) and v.path:
   asset_count+=1
   if v.path.startswith('/'):absolute.append(v.path)
   if not v.resolvedPath:missing.append((str(pr.GetPath()),a.GetName(),v.path))
report={'usd':str(P),'prims':len(list(s.Traverse())),'metersPerUnit':UsdGeom.GetStageMetersPerUnit(s),'upAxis':str(UsdGeom.GetStageUpAxis(s)),'static_collision_meshes':n,'external_asset_attributes':asset_count,'missing_assets':missing,'absolute_asset_paths':absolute,'cameras':[str(p.GetPath()) for p in s.Traverse() if p.IsA(UsdGeom.Camera)]}
(ROOT/'output/usd_validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
assert not missing and not absolute, 'USD dependency portability check failed'
