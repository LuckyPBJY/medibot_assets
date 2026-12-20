"""Explicit test-only prepared medicine fixtures; objects remain independent bodies.

Place original ward carton and bottle on thin chassis-borne test pads under the
open hands, above the conservative rail collision envelope. No static anchors,
object attachment or pose animation.
This is a pinch/lift validation fixture, not autonomous cabinet retrieval.
"""
from .model import MEDIBOT
import numpy as np

def add_fixtures(world,stage,model,args,robot_path):
    from isaacsim.core.prims import SingleRigidPrim
    from pxr import Usd,UsdGeom,UsdShade,UsdPhysics,Gf
    source=MEDIBOT/'ward/standard_patient_ward.usdc';original=Usd.Stage.Open(str(source))
    stage.DefinePrim('/FixtureMaterials').GetReferences().AddReference(str(source),'/World/_materials')
    contact=UsdShade.Material.Define(stage,'/FixtureContactMaterial')
    api=UsdPhysics.MaterialAPI.Apply(contact.GetPrim());api.CreateStaticFrictionAttr(.85);api.CreateDynamicFrictionAttr(.65);api.CreateRestitutionAttr(0.)
    frames=model.fk({});out=[]
    items=[('left','Medicine_carton_L0_0',.05,.03),('right','Cabinet_medicine_bottle_L1_8_body',.0507,.12)]
    for side,name,bottom_offset,mass in items:
        source_path='/World/'+name;path='/GraspTest_'+side
        # Align the object's cylindrical/flat body with the actual contact-pad
        # centres, rather than pinching its shoulder with the pad's lower edge.
        centres=[]
        for index in [1,2]:
            finger=model.joints[f'openarm_{side}_finger_joint{index}'].child
            link=model.root.find(f"link[@name='{finger}']")
            collision=next(c for c in link.findall('collision') if c.get('name','').endswith('_contact_pad'))
            xyz=list(map(float,collision.find('origin').get('xyz').split()))
            centres.append((frames[finger]@np.array([*xyz,1.]))[:3])
        center=np.mean(centres,axis=0)
        pad_height=float(center[2]-bottom_offset) if side=='left' else .020
        # The bottle cap extends 79.3 mm above its body origin. Keep it below
        # the palm crossbar while placing the body within the fingertip pads.
        assert pad_height>.016,'Test surface must clear the guide hulls'
        # Guide hulls extend 16 mm above the deck. A removable test pad supports
        # the entire object footprint, rather than balancing it on a rail edge.
        pad=UsdGeom.Cube.Define(stage,robot_path+'/base_link/TestPad_'+side);pad.CreateSizeAttr(1.)
        local_center=(float(center[0]),float(center[1]),pad_height/2)
        pad_xf=UsdGeom.Xformable(pad);pad_xf.AddTranslateOp().Set(Gf.Vec3d(*local_center))
        pad_xf.AddScaleOp().Set(Gf.Vec3f(.08,.07,pad_height));pad.CreateDisplayColorAttr([(0.35,0.4,0.45)])
        UsdPhysics.CollisionAPI.Apply(pad.GetPrim())
        center[:2]+=np.array([args.x,args.y]);center[2]=model.config['physics']['spawn_z']+pad_height+bottom_offset+.0008
        prim=stage.DefinePrim(path);prim.GetReferences().AddReference(str(source),source_path)
        xf=UsdGeom.Xformable(prim);xf.ClearXformOpOrder();xf.AddTranslateOp().Set(Gf.Vec3d(*map(float,center)))
        assert prim.HasAPI(UsdPhysics.RigidBodyAPI)
        measured_mass=UsdPhysics.MassAPI(prim).GetMassAttr().Get()
        assert abs(measured_mass-mass)<1e-6,(name,measured_mass)
        for child in Usd.PrimRange(original.GetPrimAtPath(source_path)):
            target=stage.GetPrimAtPath(path+str(child.GetPath())[len(source_path):])
            binding=UsdShade.MaterialBindingAPI(child).GetDirectBindingRel().GetTargets()
            if binding:
                material_path=str(binding[0]).replace('/World/_materials','/FixtureMaterials')
                material=UsdShade.Material(stage.GetPrimAtPath(material_path))
                if material:UsdShade.MaterialBindingAPI.Apply(target).Bind(material)
            if target.HasAPI(UsdPhysics.CollisionAPI):
                UsdShade.MaterialBindingAPI.Apply(target).Bind(contact,UsdShade.Tokens.strongerThanDescendants,'physics')
        body=world.scene.add(SingleRigidPrim(prim_path=path,name='grasp_test_'+side))
        out.append((side,body,mass,source_path))
    return out
