"""Actual PhysX envelope continuity, floor drops, wall impacts and doorway clearance.
Probes exist only in memory and are never saved into the delivered ward.
"""
import os,json,hashlib
from pathlib import Path
os.environ.setdefault('OMNI_KIT_ACCEPT_EULA','YES')
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'renderer':'RayTracedLighting'})
import numpy as np,carb,omni.usd
from pxr import UsdGeom,UsdPhysics,PhysxSchema,Gf
from omni.physx import get_physx_scene_query_interface
from isaacsim.core.api import SimulationContext
from isaacsim.core.prims import RigidPrim
R=Path(__file__).resolve().parents[1];O=R/'output';P=R/'standard_patient_ward.usdc';source_hash=hashlib.sha256(P.read_bytes()).hexdigest()
ctx=omni.usd.get_context();ctx.open_stage(str(P))
for _ in range(20):app.update()
s=ctx.get_stage();probes=[]
def probe(name,pos,velocity=(0,0,0),floor=False,door=False):
 path='/World/CollisionValidation/'+name
 if door:
  shape=UsdGeom.Capsule.Define(s,path);shape.CreateAxisAttr('Z');shape.CreateRadiusAttr(.30);shape.CreateHeightAttr(1.0)
 else:
  shape=UsdGeom.Sphere.Define(s,path);shape.CreateRadiusAttr(.025 if floor else .05)
 p=shape.GetPrim();UsdGeom.Xformable(p).AddTranslateOp().Set(Gf.Vec3d(*pos));UsdPhysics.CollisionAPI.Apply(p);UsdPhysics.RigidBodyAPI.Apply(p);UsdPhysics.MassAPI.Apply(p).CreateMassAttr(.1)
 api=PhysxSchema.PhysxRigidBodyAPI.Apply(p);api.CreateDisableGravityAttr(not floor);api.CreateEnableCCDAttr(True)
 pc=PhysxSchema.PhysxCollisionAPI.Apply(p);pc.CreateContactOffsetAttr(.0005);pc.CreateRestOffsetAttr(0)
 probes.append({'path':path,'name':name,'initial_position_m':pos,'initial_velocity_m_s':velocity,'floor':floor,'door':door})
floor_xy=[(x,y) for x in [-2,-1,0,1,2] for y in [-2,-1,0]]+[(-2,1),(1,2.5),(3.15,-1.85),(3.25,-1.85),(3.4,-1.85),(4,-1.85)]
for i,(x,y) in enumerate(floor_xy):probe('FloorDrop_'+str(i),(x,y,.12),floor=True)
probe('CorridorSeamRolling',(3.05,-2.1,.025),(.6,0,0),floor=True)
for name,pos,vel in [
 ('NorthWall',(1.4,3,1.3),(0,1.5,0)),('SouthWall',(-.3,-2.9,1.25),(0,-1.5,0)),
 ('WestSolidWall',(-2.8,-.2,1.55),(-1.5,0,0)),('WestWindow',(-2.8,1.9,1.6),(-1.5,0,0)),
 ('WestWindowSeam',(-2.8,2.67,1.6),(-1.5,0,0)),('EastWall',(2.85,.1,1.3),(1.5,0,0)),
 ('Ceiling',(1.5,.5,2.8),(0,0,1.5)),
 ('CurtainFront',(-2.1,2.76,1.5),(-1,0,0)),('CurtainBack',(-2.9,2.90,1.5),(1,0,0))]:probe(name,pos,vel)
probe('DoorwayRobotEnvelope',(2.7,-1.85,.90),(1,0,0),door=True)
sim=SimulationContext(physics_dt=1/240,rendering_dt=1/60,stage_units_in_meters=1,physics_prim_path='/World/PhysicsScene',backend='numpy',device='cpu')
view=RigidPrim([p['path'] for p in probes],name='environment_probes',reset_xform_properties=False)
sim.initialize_physics();sim.play();view.initialize();query=get_physx_scene_query_interface()
def overlap(center,radius=.001):
 hits=[]
 def cb(h):hits.append(str(h.collision));return True
 query.overlap_sphere(radius,carb.Float3(*center),cb,False);return hits
checks=[]
# Test the whole floor on a 20 cm grid, plus the room/corridor seam at 1 cm spacing.
points=[(float(x),float(y),-.005) for x in np.arange(-3.1,3.11,.2) for y in np.arange(-3.3,3.31,.2)]
points.extend((float(x),-1.85,-.005) for x in np.arange(3.1,4.71,.01))
for pos in points:
 hits=overlap(pos);checks.append({'category':'floor_continuity','position_m':pos,'passed':any(p in ['/World/Floor/CollisionBox','/World/Corridor_floor/CollisionBox'] for p in hits)})
# Rays cross only the narrow wall zone, so nearby furniture cannot hide a missing wall.
for side in ['north','south','west','east']:
 for t in np.linspace(-3.3 if side in ['west','east'] else -3.1,3.3 if side in ['west','east'] else 3.1,49):
  for z in [.05,.5,1.025,1.05,1.5,2.65,2.69,2.9,3.05]:
   if side=='east' and -2.5<float(t)<-1.2 and z<2.34:continue
   pos,normal=({'north':((float(t),3.38,z),(0,1,0)),'south':((float(t),-3.38,z),(0,-1,0)),'west':((-3.16,float(t),z),(-1,0,0)),'east':((3.16,float(t),z),(1,0,0))})[side]
   hit=query.raycast_closest(carb.Float3(*pos),carb.Float3(*normal),.25)
   checks.append({'category':side+'_envelope','position_m':pos,'passed':bool(hit['hit'])})
# Furniture hollows and rail gaps must remain accessible; surfaces must block.
for name,pos,radius,expected in [
 ('sink_bowl_interior',(-2.89,-1.25,.81),.005,False),
 ('sink_bowl_bottom',(-2.89,-1.25,.725),.003,True),
 ('bed_rail_gap',(-.30,1.82,.34),.005,False),
 ('bed_rail_surface',(-.30,1.82,.512),.005,True)]:
 hits=overlap(pos,radius);checks.append({'category':name,'position_m':pos,'passed':bool(hits)==expected,'hits':hits})
# The parked curtain blocks contact from both sides; the posed patient and duvet have surfaces.
for name,pos,direction,expected_fragment in [
 ('curtain_from_room',(-2.2,2.82,1.5),(-1,0,0),'Parked_privacy_curtain'),
 ('curtain_from_wall',(-2.8,2.82,1.5),(1,0,0),'Parked_privacy_curtain'),
 ('patient_surface',(-.8,2.66,1.0),(0,0,-1),'Patient_'),
 ('duvet_surface',(-.8,1.7,1.0),(0,0,-1),'Draped_lower_body_blanket')]:
 hit=query.raycast_closest(carb.Float3(*pos),carb.Float3(*direction),.7)
 checks.append({'category':name,'position_m':pos,'passed':bool(hit['hit']) and expected_fragment in str(hit.get('collision','')),'hit':str(hit.get('collision',''))})
# Set impact velocities in the exact order of the tensor view.
by_path={p['path']:p for p in probes};vel=np.array([by_path[p]['initial_velocity_m_s'] for p in view.prim_paths],dtype=np.float32);view.set_linear_velocities(vel)
# One second allows the doorway capsule to cross the wall; do not let it reach the corridor edge.
trajectory=[]
for _ in range(240):
 sim.step(render=False);poses,_=view.get_world_poses();trajectory.append(np.array(poses))
trajectory=np.stack(trajectory)
positions,_=view.get_world_poses();positions=np.array(positions);results=[]
for index,(path,pos) in enumerate(zip(view.prim_paths,positions)):
 p=by_path[path];name=p['name']
 if p['floor']:
  passed=abs(float(pos[2])-.025)<.002
  if name=='CorridorSeamRolling':passed=passed and float(pos[0])>3.4
 elif p['door']:passed=float(pos[0])>3.55 and abs(float(pos[1])+1.85)<.01
 elif name=='NorthWall':passed=3.20<float(pos[1])<3.41
 elif name=='SouthWall':passed=-3.41<float(pos[1])<-3.20
 elif name in ['WestSolidWall','WestWindow','WestWindowSeam']:
  # Window-frame corners can redirect a sphere along Y before it reaches the glass.
  passed=float(trajectory[:,index,0].min())>=-3.185 and float(trajectory[:,index,0].min())<-3.0
 elif name=='EastWall':passed=3.0<float(pos[0])<3.21
 elif name=='CurtainFront':passed=-2.585<float(trajectory[:,index,0].min())<-2.3
 elif name=='CurtainBack':passed=-2.7<float(trajectory[:,index,0].max())<-2.375
 else:passed=2.98<float(pos[2])<3.11
 results.append({**p,'final_position_m':list(map(float,pos)),'trajectory_min_m':trajectory[:,index,:].min(axis=0).tolist(),'trajectory_max_m':trajectory[:,index,:].max(axis=0).tolist(),'passed':bool(passed)})
# Let dropped objects rest for another two seconds, after recording the doorway crossing.
for _ in range(480):sim.step(render=False)
final,_=view.get_world_poses()
for path,pos in zip(view.prim_paths,np.array(final)):
 if by_path[path]['floor']:
  checks.append({'category':'floor_rest','position_m':list(map(float,pos)),'passed':abs(float(pos[2])-.025)<.002})
failed=[c for c in checks+results if not c['passed']]
report={'source_usd_sha256':source_hash,'physics_hz':240,'physics_seconds':3,'continuity_and_rest_checks':len(checks),'wall_and_floor_probe_count':len(probes),'robot_doorway_probe':{'diameter_m':.60,'total_height_m':1.60,'scope':'collision clearance only; not the actual Medibot motion planner'},'queries_passed':len(checks)-sum(not c['passed'] for c in checks),'probe_results':results,'failures':failed,'all_passed':not failed}
(O/'environment_physics_validation.json').write_text(json.dumps(report,indent=2));print('ENVIRONMENT_PHYSICS_RESULT',json.dumps(report,indent=2),flush=True)
sim.stop();app.close();assert hashlib.sha256(P.read_bytes()).hexdigest()==source_hash;assert not failed,failed
