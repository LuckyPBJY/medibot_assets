"""Isaac Sim settings required in addition to the standard URDF for physical grasping.
Call configure(stage, robot_root, urdf_path) after import and before World.reset().
Enable parse_mimic, disable convex_decomp, and merge fixed joints during import.
Only finger joint1 on each side is driven; joint2 follows via PhysX mimic.
"""
import xml.etree.ElementTree as ET

def configure(stage, robot_root, urdf_path):
 from pxr import Usd,UsdPhysics,UsdShade,PhysxSchema
 root=stage.GetPrimAtPath(robot_root)
 effort={j.get('name'):float(j.find('limit').get('effort','40')) for j in ET.parse(urdf_path).getroot().findall('joint') if j.find('limit') is not None}
 material=UsdShade.Material.Define(stage,str(root.GetPath())+'/GripperContactMaterial');physics=UsdPhysics.MaterialAPI.Apply(material.GetPrim());physics.CreateStaticFrictionAttr(1.2);physics.CreateDynamicFrictionAttr(1.0);physics.CreateRestitutionAttr(0)
 for prim in Usd.PrimRange(root):
  if prim.HasAPI(UsdPhysics.CollisionAPI):
   c=PhysxSchema.PhysxCollisionAPI.Apply(prim);c.CreateContactOffsetAttr(.0005);c.CreateRestOffsetAttr(0)
   if '_finger' in str(prim.GetPath()):UsdShade.MaterialBindingAPI.Apply(prim).Bind(material,UsdShade.Tokens.strongerThanDescendants,'physics')
  if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
   a=PhysxSchema.PhysxArticulationAPI.Apply(prim);a.CreateSolverPositionIterationCountAttr(64);a.CreateSolverVelocityIterationCountAttr(16);a.CreateEnabledSelfCollisionsAttr(True)
  for schema in prim.GetAppliedSchemas():
   if schema.startswith('PhysxMimicJointAPI:'):
    prefix='physxMimicJoint:'+schema.split(':',1)[1]+':'
    prim.GetAttribute(prefix+'naturalFrequency').Set(2000.);prim.GetAttribute(prefix+'dampingRatio').Set(1.)
  for typ in ['angular','linear']:
   if not prim.HasAPI(UsdPhysics.DriveAPI,typ):continue
   d=UsdPhysics.DriveAPI(prim,typ)
   if typ=='linear' and 'finger_joint' in prim.GetName():
    follower=prim.GetName().endswith('2');d.CreateTypeAttr('force');d.CreateStiffnessAttr(0 if follower else 1000);d.CreateDampingAttr(0 if follower else 80);d.CreateMaxForceAttr(0 if follower else 10)
   elif typ=='angular' and prim.GetName().startswith('openarm_'):
    d.CreateTypeAttr('acceleration');d.CreateStiffnessAttr(10000);d.CreateDampingAttr(300);d.CreateMaxForceAttr(effort.get(prim.GetName(),40))
 return {'contact_offset_m':.0005,'finger_drive_type':'force','finger_max_force_N':10,'mimic_natural_frequency':2000,'mimic_damping_ratio':1.0,'solver_position_iterations':64,'solver_velocity_iterations':16}
