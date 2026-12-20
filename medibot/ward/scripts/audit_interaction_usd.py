"""Check final physics ownership, fixed furniture, portability and visual preservation."""
from pathlib import Path
import json,hashlib
import numpy as np
from pxr import Usd,UsdGeom,UsdPhysics,Sdf
R=Path(__file__).resolve().parents[1];O=R/'output';P=R/'standard_patient_ward.usdc'
s=Usd.Stage.Open(str(P));visual=Usd.Stage.Open(str(R/'standard_patient_ward_visual.usdc'))
m=json.loads((O/'interaction_physics_manifest.json').read_text());bodies={b['path'] for b in m['bodies']};proxies={c['path'] for c in m['collision_proxies']}
actual_bodies={str(p.GetPath()) for p in s.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)}
assert actual_bodies==bodies and len(bodies)==126
assert not [p for p in s.Traverse() if p.IsA(UsdPhysics.Joint)]
colliders=[p for p in s.Traverse() if p.HasAPI(UsdPhysics.CollisionAPI)]
dynamic_shapes=set()
for p in colliders:
 a=p.GetParent();dynamic=False
 while a:
  if str(a.GetPath()) in bodies:dynamic=True;break
  a=a.GetParent()
 if dynamic:dynamic_shapes.add(str(p.GetPath()))
 if dynamic and p.IsA(UsdGeom.Mesh):assert UsdPhysics.MeshCollisionAPI(p).GetApproximationAttr().Get()=='convexHull',p.GetPath()
# Architecture must have one explicit box collider, without duplicate visual-mesh collision.
architecture=['Floor','Corridor_floor','Headwall','Medication_wall','West_lower_wall','West_upper_wall','West_solid_south','West_solid_north','East_wall_north','East_wall_south','Door_lintel','Ceiling']
for name in architecture:
 p=s.GetPrimAtPath('/World/'+name);cs=[q for q in Usd.PrimRange(p) if q.HasAPI(UsdPhysics.CollisionAPI)]
 assert len(cs)==1 and cs[0].IsA(UsdGeom.Cube),(name,cs)
assert s.GetPrimAtPath('/World/InteractionPhysics/WindowOpeningBarrier/CollisionBox').HasAPI(UsdPhysics.CollisionAPI)
missing=[];absolute=[];assets=0
for p in s.Traverse():
 for a in p.GetAttributes():
  v=a.Get()
  if isinstance(v,Sdf.AssetPath) and v.path:
   assets+=1
   if v.path.startswith('/'):absolute.append(v.path)
   if not v.resolvedPath:missing.append([str(p.GetPath()),a.GetName(),v.path])
assert not missing and not absolute
# Every original rendered mesh has the same points and world transform after regrouping.
remap={x['from']:x['to'] for x in m['regrouped_visual_parts']};cache=UsdGeom.XformCache();vcache=UsdGeom.XformCache();checked=0
for old in visual.Traverse():
 if not old.IsA(UsdGeom.Mesh):continue
 path=str(old.GetPath());root='/'.join(path.split('/')[:3]);newpath=remap.get(root,root)+path[len(root):];new=s.GetPrimAtPath(newpath)
 assert new and new.IsActive(),newpath
 assert np.allclose(np.array(UsdGeom.Mesh(old).GetPointsAttr().Get()),np.array(UsdGeom.Mesh(new).GetPointsAttr().Get()),atol=1e-8),newpath
 assert np.allclose(np.array(cache.GetLocalToWorldTransform(new)),np.array(vcache.GetLocalToWorldTransform(old)),atol=1e-6),newpath
 checked+=1
report={'usd':str(P),'source_usd_sha256':hashlib.sha256(P.read_bytes()).hexdigest(),'prims':len(list(s.Traverse())),'metersPerUnit':UsdGeom.GetStageMetersPerUnit(s),'upAxis':str(UsdGeom.GetStageUpAxis(s)),'collision_shapes':len(colliders),'interaction_collision_proxies':len(proxies),'static_collision_meshes':sum(p.IsA(UsdGeom.Mesh) and str(p.GetPath()) not in dynamic_shapes for p in colliders),'static_collision_shapes':len(colliders)-len(dynamic_shapes),'dynamic_collision_shapes':len(dynamic_shapes),'dynamic_rigid_bodies':len(bodies),'furniture_doors_drawers_IV_stand_fixed':True,'joints':0,'architecture_box_colliders':len(architecture),'window_aperture_sealed':True,'unchanged_visual_meshes':checked,'external_asset_attributes':assets,'missing_assets':missing,'absolute_asset_paths':absolute,'cameras':[str(p.GetPath()) for p in s.Traverse() if p.IsA(UsdGeom.Camera)]}
(O/'usd_validation.json').write_text(json.dumps(report,indent=2));print('INTERACTION_USD_AUDIT_PASSED',len(bodies),len(colliders),checked)
