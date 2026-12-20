"""Author robot-interaction colliders without changing the ward's visual layout.
Furniture/doors/drawers/connected IV stand stay fixed; stock cartons/bottles become independent rigid bodies.
Run with Isaac Sim's Python, after export_usd.py and finish_usd.py.
"""
import os,json,re,math,shutil
from pathlib import Path
os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'renderer':'RayTracedLighting'})
import omni.usd
from pxr import Usd,UsdGeom,UsdPhysics,UsdShade,PhysxSchema,Sdf,Gf
R=Path(__file__).resolve().parents[1];O=R/'output';P=R/'standard_patient_ward.usdc'
# Keep a clean visual source for repeatable rebuilding and for comparing transforms.
visual=R/'standard_patient_ward_visual.usdc'
source=Usd.Stage.Open(str(P))
if source.GetRootLayer().customLayerData.get('interactionPhysicsRevision'):
 assert visual.exists(), 'Clean visual source is required to rebuild physics'
 del source
 shutil.copy2(visual,P)
 Sdf.Layer.FindOrOpen(str(P)).Reload()
else:
 del source
 shutil.copy2(P,visual)
ctx=omni.usd.get_context();ctx.open_stage(str(P))
for _ in range(15):app.update()
s=ctx.get_stage();layer=s.GetRootLayer();bp=json.loads((O/'collision_blueprint.json').read_text());xc=UsdGeom.XformCache()
roots={p.GetName():p for p in s.GetPrimAtPath('/World').GetChildren()};worlds={n:Gf.Matrix4d(xc.GetLocalToWorldTransform(p)) for n,p in roots.items() if p.IsA(UsdGeom.Xformable)}
material=UsdShade.Material.Define(s,'/World/InteractionPhysics/ContactMaterial')
pm=UsdPhysics.MaterialAPI.Apply(material.GetPrim());pm.CreateStaticFrictionAttr(.85);pm.CreateDynamicFrictionAttr(.65);pm.CreateRestitutionAttr(0)
scene=UsdPhysics.Scene.Get(s,'/World/PhysicsScene');scene.CreateGravityDirectionAttr((0,0,-1));scene.CreateGravityMagnitudeAttr(9.81)
ps=PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim());ps.CreateTimeStepsPerSecondAttr(240);ps.CreateEnableCCDAttr(True);ps.CreateSolverTypeAttr('TGS');ps.CreateEnableStabilizationAttr(True);ps.CreateEnableSceneQuerySupportAttr(True);ps.CreateEnableGPUDynamicsAttr(False);ps.CreateBroadphaseTypeAttr('MBP')
colliders=[];bodies=[];moved=[]
def set_pose(prim,translate=None,rotate=None,scale=None):
 xf=UsdGeom.Xformable(prim);xf.ClearXformOpOrder()
 if translate is not None:xf.AddTranslateOp().Set(Gf.Vec3d(*translate))
 if rotate is not None:xf.AddOrientOp().Set(Gf.Quatf(rotate.GetReal(),Gf.Vec3f(*rotate.GetImaginary())))
 if scale is not None:xf.AddScaleOp().Set(Gf.Vec3f(*scale))
def collider(prim,role):
 UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr(True)
 api=PhysxSchema.PhysxCollisionAPI.Apply(prim);api.CreateContactOffsetAttr(.0005);api.CreateRestOffsetAttr(0)
 UsdShade.MaterialBindingAPI.Apply(prim).Bind(material,UsdShade.Tokens.weakerThanDescendants,'physics')
 UsdGeom.Imageable(prim).CreateVisibilityAttr('invisible');UsdGeom.Imageable(prim).CreatePurposeAttr('guide')
 prim.CreateAttribute('interaction:colliderRole',Sdf.ValueTypeNames.String,custom=True).Set(role)
 colliders.append({'path':str(prim.GetPath()),'type':prim.GetTypeName(),'role':role})
 return prim

def box(parent,name,lo,hi,role):
 dims=[max(hi[i]-lo[i],.0005) for i in range(3)];center=[(lo[i]+hi[i])/2 for i in range(3)]
 sh=UsdGeom.Cube.Define(s,parent.AppendChild(name));sh.CreateSizeAttr(1);set_pose(sh.GetPrim(),center,scale=dims);return collider(sh.GetPrim(),role)
def cylinder(parent,name,center,radius,height,role):
 sh=UsdGeom.Cylinder.Define(s,parent.AppendChild(name));sh.CreateAxisAttr('Z');sh.CreateRadiusAttr(radius);sh.CreateHeightAttr(height);set_pose(sh.GetPrim(),center);return collider(sh.GetPrim(),role)
def convex_cylinder(parent,name,center,radius,height,role):
 # Explicit flat-bottom hull avoids the engine's implicit cylinder contact approximation.
 N=32;pts=[Gf.Vec3f(center[0]+radius*math.cos(2*math.pi*i/N),center[1]+radius*math.sin(2*math.pi*i/N),center[2]+z*height/2) for z in [-1,1] for i in range(N)]
 faces=[list(reversed(range(N))),list(range(N,2*N))]+[[i,(i+1)%N,(i+1)%N+N,i+N] for i in range(N)]
 sh=UsdGeom.Mesh.Define(s,parent.AppendChild(name));sh.CreatePointsAttr(pts);sh.CreateFaceVertexCountsAttr([len(f) for f in faces]);sh.CreateFaceVertexIndicesAttr([i for f in faces for i in f]);sh.CreateSubdivisionSchemeAttr('none')
 UsdPhysics.MeshCollisionAPI.Apply(sh.GetPrim()).CreateApproximationAttr('convexHull');collider(sh.GetPrim(),role)
def capsule(parent,name,a,b,radius,role):
 a,b=Gf.Vec3d(*a),Gf.Vec3d(*b);direction=b-a
 if direction.GetLength()<.0001:return
 sh=UsdGeom.Capsule.Define(s,parent.AppendChild(name));sh.CreateAxisAttr('Z');sh.CreateRadiusAttr(radius);sh.CreateHeightAttr(direction.GetLength());set_pose(sh.GetPrim(),(a+b)/2,Gf.Rotation(Gf.Vec3d(0,0,1),direction.GetNormalized()).GetQuat());collider(sh.GetPrim(),role)
def convex_ellipsoid(parent,name,center,radii,role):
 pts=[];faces=[];N=16;K=8
 for j in range(K+1):
  t=math.pi*j/K
  for i in range(N):
   a=2*math.pi*i/N;pts.append(Gf.Vec3f(center[0]+radii[0]*math.sin(t)*math.cos(a),center[1]+radii[1]*math.sin(t)*math.sin(a),center[2]+radii[2]*math.cos(t)))
 for j in range(K):
  for i in range(N):a=j*N+i;b=j*N+(i+1)%N;faces.extend([(a,b,b+N),(a,b+N,a+N)])
 sh=UsdGeom.Mesh.Define(s,parent.AppendChild(name));sh.CreatePointsAttr(pts);sh.CreateFaceVertexCountsAttr([3]*len(faces));sh.CreateFaceVertexIndicesAttr([v for f in faces for v in f]);sh.CreateSubdivisionSchemeAttr('none');UsdPhysics.MeshCollisionAPI.Apply(sh.GetPrim()).CreateApproximationAttr('convexHull');collider(sh.GetPrim(),role)

def strip(pr):
 for p in Usd.PrimRange(pr):
  p.RemoveAPI(UsdPhysics.CollisionAPI);p.RemoveAPI(UsdPhysics.MeshCollisionAPI);p.RemoveAPI(PhysxSchema.PhysxCollisionAPI)

def attach_parts(main_name,part_names):
 main=roots[main_name];mw=worlds[main_name];before=[]
 for name in part_names:
  if name==main_name:continue
  src=roots[name];dst=main.GetPath().AppendChild('Visual_'+name)
  assert Sdf.CopySpec(layer,src.GetPath(),layer,dst),name
  p=s.GetPrimAtPath(dst);xf=UsdGeom.Xformable(p);xf.ClearXformOpOrder();xf.AddTransformOp().Set(worlds[name]*mw.GetInverse())
  src.SetActive(False);moved.append({'from':str(src.GetPath()),'to':str(dst)})
  actual=UsdGeom.XformCache().GetLocalToWorldTransform(p);error=max(abs(actual[i][j]-worlds[name][i][j]) for i in range(4) for j in range(4));assert error<1e-6,(name,error)
 return main

def rigid(prim,mass,kind):
 UsdPhysics.RigidBodyAPI.Apply(prim).CreateRigidBodyEnabledAttr(True);UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(mass)
 api=PhysxSchema.PhysxRigidBodyAPI.Apply(prim);api.CreateEnableCCDAttr(True);api.CreateSolverPositionIterationCountAttr(12);api.CreateSolverVelocityIterationCountAttr(4);api.CreateLinearDampingAttr(.05);api.CreateAngularDampingAttr(.3);api.CreateMaxDepenetrationVelocityAttr(1)
 prim.CreateAttribute('interaction:role',Sdf.ValueTypeNames.String,custom=True).Set('graspable_'+kind)
 bodies.append({'path':str(prim.GetPath()),'name':prim.GetName(),'kind':kind,'mass_kg':mass,'initial_world_matrix':[list(row) for row in worlds[prim.GetName()]]})

cartons=[n for n in roots if re.fullmatch(r'(Medicine_carton_L\d+_\d+|Cabinet_medicine_carton_L\d+_\d+)',n)]
bottles=[n[:-5] for n in roots if re.fullmatch(r'(Oral_bottle_\d+|Stored_IV_bottle_\d+_\d+|Cabinet_medicine_bottle_L\d+_\d+)_body',n)]
assert len(cartons)==72 and len(bottles)==54
stock_parts=set()
for n in cartons:
 stock_parts.update(name for name in roots if name==n or name.startswith(n+'_'))
for n in bottles:stock_parts.update(name for name in roots if name.startswith(n+'_'))
# Static compound furniture uses part-sized boxes/cylinders, never one hull across the open shelves.
static_targets=[n for n in roots if n.startswith(('Rack_','Cabinet_shelf','LockableMedicineCabinet','LeftBedsideCabinet','RightBedsideCabinet','IV_','Drip_')) and n not in stock_parts]
for n in stock_parts|set(static_targets):strip(roots[n])
# All printed text, tubing, liquids and soft decorations remain visual-only.
for n,entry in bp.items():
 if n in roots and entry['type']=='FONT':strip(roots[n])
for n in ['Infusion_line','IV_bottle_solution','Chamber_fluid']:
 if n in roots:strip(roots[n])
for n in static_targets:
 p=roots[n];entry=bp.get(n)
 if not entry or entry['type']=='FONT' or any(k in n for k in ['label','Label','solution','adhesive','cannula']):continue
 lo,hi=entry['bounds_local_m'];center=[(a+b)/2 for a,b in zip(lo,hi)];dims=[b-a for a,b in zip(lo,hi)]
 if 'centerline_local_m' in entry:
  for i,(a,b) in enumerate(zip(entry['centerline_local_m'],entry['centerline_local_m'][1:])):capsule(p.GetPath(),f'CollisionSegment_{i:02d}',a,b,entry['radius_m'],'fixed_IV_open_hook_or_hanger')
 elif n.startswith(('IV_outer_pole','IV_inner_pole','IV_crossbar','IV_height_collar','IV_base_spoke','IV_caster','IV_inverted_neck','IV_rubber_stop','Drip_')) or n.endswith('_handle') or '_handle_' in n:
  cylinder(p.GetPath(),'CollisionCylinder',center,max(dims[0],dims[1])/2,dims[2],'fixed_structure')
 elif n=='IV_bottle_body':convex_ellipsoid(p.GetPath(),'CollisionBottle',center,[d/2 for d in dims],'fixed_hanging_bottle')
 else:box(p.GetPath(),'CollisionBox',lo,hi,'fixed_structure')
# Replace remaining procedural architecture/furniture surfaces with explicit primitives.
# Imported concave chair and recessed basin retain their detailed static triangle meshes.
environment=[]
for n,p in roots.items():
 if n in stock_parts or n in static_targets:continue
 if n in ['Exterior_sky','Blind_pull','Call_handset_cable','Window_glass']:
  strip(p);continue
 entry=bp.get(n)
 if not entry:continue
 if n.startswith(('Ceiling_curtain_track','Curtain_track_ceiling_mount')):
  for q in Usd.PrimRange(p):
   if q.IsA(UsdGeom.Mesh):UsdPhysics.CollisionAPI.Apply(q)
 if not any(q.HasAPI(UsdPhysics.CollisionAPI) for q in Usd.PrimRange(p)):continue
 hint=entry.get('primitive_hint');lo,hi=entry['bounds_local_m'];center=[(a+b)/2 for a,b in zip(lo,hi)];dims=[b-a for a,b in zip(lo,hi)]
 # Retain the bed mattress's rounded corners and the pillow's exact support surface.
 if hint=='box' and n!='HospitalBed_mattress':
  # Join corridor to the main floor at X=3.3 without duplicate coplanar contact faces.
  if n=='Corridor_floor':lo=list(lo);lo[0]=3.3-float(worlds[n][3][0])
  strip(p);box(p.GetPath(),'CollisionBox',lo,hi,'fixed_environment');environment.append(n)
 elif hint=='cylinder':
  strip(p);convex_cylinder(p.GetPath(),'CollisionCylinder',center,max(dims[:2])/2,dims[2],'fixed_environment');environment.append(n)
 elif entry['type']=='CURVE' and 'centerline_local_m' in entry:
  strip(p)
  for i,(a,b) in enumerate(zip(entry['centerline_local_m'],entry['centerline_local_m'][1:])):capsule(p.GetPath(),f'CollisionSegment_{i:02d}',a,b,entry['radius_m'],'fixed_environment_curve')
  environment.append(n)
# Fixed contact surfaces for the posed patient, duvet and parked curtain.
# These provide contact boundaries, without adding human/cloth dynamics.
fixed_surfaces=[]
for n,p in roots.items():
 if n.startswith('Patient_') or n=='Draped_lower_body_blanket':
  for q in Usd.PrimRange(p):
   if q.IsA(UsdGeom.Mesh):
    UsdPhysics.CollisionAPI.Apply(q);UsdPhysics.MeshCollisionAPI.Apply(q).CreateApproximationAttr('none');fixed_surfaces.append(str(q.GetPath()))
 if n=='Parked_privacy_curtain':
  # Rendering doubleSided does not provide reverse-side PhysX ray/contact geometry.
  # Close a 2 mm thick sheet along the folded fabric, rather than filling its whole AABB.
  strip(p);original=next(q for q in p.GetChildren() if q.IsA(UsdGeom.Mesh));mesh=UsdGeom.Mesh(original)
  raw=mesh.GetPointsAttr().Get();N=len(raw);pts=[Gf.Vec3f(v[0]+dx,v[1],v[2]) for dx in [.001,-.001] for v in raw]
  counts=mesh.GetFaceVertexCountsAttr().Get();indices=list(mesh.GetFaceVertexIndicesAttr().Get());front=[];offset=0;edges={}
  for count in counts:
   face=indices[offset:offset+count];offset+=count;front.append(face)
   for a,b in zip(face,face[1:]+face[:1]):edges.setdefault(tuple(sorted((a,b))),[]).append((a,b))
  faces=front+[[i+N for i in reversed(face)] for face in front]
  faces.extend([[b,a,a+N,b+N] for occurrences in edges.values() if len(occurrences)==1 for a,b in occurrences])
  sh=UsdGeom.Mesh.Define(s,p.GetPath().AppendChild('CollisionClosedFabric'));sh.CreatePointsAttr(pts);sh.CreateFaceVertexCountsAttr([len(f) for f in faces]);sh.CreateFaceVertexIndicesAttr([i for f in faces for i in f]);sh.CreateSubdivisionSchemeAttr('none');UsdPhysics.MeshCollisionAPI.Apply(sh.GetPrim()).CreateApproximationAttr('none');collider(sh.GetPrim(),'fixed_parked_fabric');fixed_surfaces.append(str(sh.GetPath()))
# Seal the entire actual west-wall window aperture, including frame/glazing seams.
# It remains a solid window; this barrier never spans the east doorway.
window=UsdGeom.Xform.Define(s,'/World/InteractionPhysics/WindowOpeningBarrier')
box(window.GetPath(),'CollisionBox',[-3.236,0,1.0],[-3.224,2.7,2.66],'fixed_window_aperture')
for n in cartons:
 parts=[name for name in roots if name==n or name.startswith(n+'_')];p=attach_parts(n,parts);lo,hi=bp[n]['bounds_local_m'];box(p.GetPath(),'CollisionBox',lo,hi,'medicine_carton');rigid(p,.030,'carton')
for n in bottles:
 main=n+'_body';parts=[name for name in roots if name.startswith(n+'_')];p=attach_parts(main,parts)
 lo,hi=bp[main]['bounds_local_m'];r=max(hi[0]-lo[0],hi[1]-lo[1])/2;h=(hi[2]-lo[2])/.78
 # The rigid-body frame is the original body-cylinder center, 0.39*h above the support surface.
 convex_cylinder(p.GetPath(),'CollisionBody',(0,0,0),r,.78*h,'medicine_bottle_body')
 convex_ellipsoid(p.GetPath(),'CollisionShoulder',(0,0,.39*h),(r,r,.08*h),'medicine_bottle_shoulder')
 cylinder(p.GetPath(),'CollisionNeck',(0,0,.45*h),r*.52,.14*h,'medicine_bottle_neck')
 cylinder(p.GetPath(),'CollisionCap',(0,0,.555*h),r*.60,.11*h,'medicine_bottle_cap')
 rigid(p,.120 if ('Stored_IV' in n or '_L1_' in n) else .070,'bottle')
# Tune the remaining static environment contacts too; labels are never physical obstacles.
for pr in s.Traverse():
 if pr.HasAPI(UsdPhysics.CollisionAPI):
  api=PhysxSchema.PhysxCollisionAPI.Apply(pr);api.CreateContactOffsetAttr(.0005);api.CreateRestOffsetAttr(0)
  UsdShade.MaterialBindingAPI.Apply(pr).Bind(material,UsdShade.Tokens.weakerThanDescendants,'physics')
# No new joints or furniture rigid bodies: doors, drawers and stand are fixed by the user's choice.
layer.customLayerData={**layer.customLayerData,'interactionPhysicsRevision':'fixed_environment_graspable_medicines_v2'};layer.Save()
report={'scene':str(P),'physics_hz':240,'solver':'TGS','contact_offset_m':.0005,'rest_offset_m':0,'fixed_furniture':True,'fixed_doors_and_drawers':True,'fixed_IV_stand':True,'dynamic_stock_count':len(bodies),'carton_count':len(cartons),'bottle_count':len(bottles),'mass_values_are_tunable_assumptions':True,'bodies':bodies,'collision_proxies':colliders,'regrouped_visual_parts':moved,'environment_replaced_objects':environment,'fixed_contact_surfaces':fixed_surfaces,'window_aperture_sealed':True,'physics_material':{'static_friction':.85,'dynamic_friction':.65,'restitution':0}}
(O/'interaction_physics_manifest.json').write_text(json.dumps(report,indent=2));print('INTERACTION_PHYSICS_AUTHORED',len(bodies),len(colliders),flush=True)
app.close()
