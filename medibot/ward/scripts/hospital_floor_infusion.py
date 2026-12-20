"""Reusable infusion bottle with an integral, open hanging ring.

Bottle/shoulder/neck/ring are one watertight connected visual solid. One rigid
body owns all collision parts; the ring uses capsules so its hole stays open.
"""
from pathlib import Path
import json,hashlib,os,math
import isaacsim
import numpy as np,trimesh
from pxr import Usd,UsdGeom,UsdShade,UsdPhysics,Sdf,Gf
from PIL import Image,ImageDraw,ImageFont

PARAMETERS={'body_flat_half_thickness_m':.021,'body_radius_m':.023,'ring_major_radius_m':.0195,'ring_tube_radius_m':.0025,
            'ring_center_z_m':-.070,'ring_outer_diameter_m':.044,'ring_inner_diameter_m':.034,
            'cap_tip_z_m':.0845,'mass_kg':.12,'ring_collision_segments':32}

def profile_mesh(profile,sections=96):
    points=[(r*math.cos(a),r*math.sin(a),z) for z,r in profile for a in np.linspace(0,2*math.pi,sections,endpoint=False)]
    faces=[]
    for row in range(len(profile)-1):
        for i in range(sections):
            j=(i+1)%sections;a=row*sections+i;b=row*sections+j;c=(row+1)*sections+j;d=(row+1)*sections+i
            faces.extend([(a,b,c),(a,c,d)])
    bottom=len(points);points.append((0,0,profile[0][0]));top=len(points);points.append((0,0,profile[-1][0]))
    for i in range(sections):
        j=(i+1)%sections;faces.extend([(bottom,j,i),(top,(len(profile)-1)*sections+i,(len(profile)-1)*sections+j)])
    mesh=trimesh.Trimesh(vertices=points,faces=faces,process=True);assert mesh.is_volume
    return mesh

def build_asset(root):
    folder=root/'assets/infusion_bottle';folder.mkdir(parents=True,exist_ok=True)
    cache=folder/'integral_body.stl';stamp=folder/'geometry.json';signature=hashlib.sha256(json.dumps(PARAMETERS,sort_keys=True).encode()).hexdigest()
    if not cache.exists() or not stamp.exists() or json.loads(stamp.read_text()).get('parameter_sha256')!=signature:
        body=profile_mesh([(-.050,.020),(-.048,.023),(.047,.023),(.052,.022),(.064,.011),(.076,.011)])
        body.vertices[:,1]=np.clip(body.vertices[:,1],-.021,.021)
        ring=trimesh.creation.torus(major_radius=.0195,minor_radius=.0025,major_sections=96,minor_sections=16)
        ring.apply_transform(trimesh.transformations.rotation_matrix(math.pi/2,[1,0,0]));ring.apply_translation((0,0,-.070))
        # Boolean in millimetres to avoid Blender's absolute merge tolerance
        # erasing the sub-millimetre intersection triangles. Return to metres.
        body.apply_scale(1000);ring.apply_scale(1000)
        united=trimesh.boolean.union([body,ring],engine='blender',use_exact=True)
        united.merge_vertices(merge_tex=True,merge_norm=True);united.process(validate=True)
        assert united.is_watertight and united.body_count==1 and united.euler_number==0,(united.is_watertight,united.body_count,united.euler_number)
        united.apply_scale(.001)
        united.export(cache)
        stamp.write_text(json.dumps({'parameter_sha256':signature,'parameters':PARAMETERS,'watertight':True,'connected_components':1,'euler_number':0,'ring_is_boolean_union_with_body':True,'volume_m3':float(united.volume)},indent=2)+'\n')
    mesh=trimesh.load(cache,force='mesh');assert mesh.is_watertight and mesh.body_count==1 and mesh.euler_number==0
    temporary=folder/'.infusion_bottle_build.usdc';target=folder/'infusion_bottle.usdc'
    if temporary.exists():temporary.unlink()
    stage=Usd.Stage.CreateNew(str(temporary));body=UsdGeom.Xform.Define(stage,'/InfusionBottle');stage.SetDefaultPrim(body.GetPrim());UsdGeom.SetStageMetersPerUnit(stage,1);UsdGeom.SetStageUpAxis(stage,'Z')
    UsdPhysics.RigidBodyAPI.Apply(body.GetPrim());UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(.12)
    body.GetPrim().AddAppliedSchema('PhysxRigidBodyAPI')
    body.GetPrim().CreateAttribute('physxRigidBody:enableCCD',Sdf.ValueTypeNames.Bool).Set(True)
    body.GetPrim().CreateAttribute('physxRigidBody:angularDamping',Sdf.ValueTypeNames.Float).Set(.15)
    body.GetPrim().SetCustomDataByKey('objectType','infusion_bottle_integral_ring')
    def mat(name,color,rough=.4,opacity=1):
        m=UsdShade.Material.Define(stage,'/InfusionBottle/Looks/'+name);s=UsdShade.Shader.Define(stage,m.GetPath().AppendChild('Shader'));s.CreateIdAttr('UsdPreviewSurface')
        s.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color));s.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(rough);s.CreateInput('opacity',Sdf.ValueTypeNames.Float).Set(opacity)
        m.CreateSurfaceOutput().ConnectToSource(s.ConnectableAPI(),'surface');return m
    plastic=mat('IntegralPlastic',(.70,.84,.86),.32,1);cap=mat('Cap',(.03,.35,.42),.3);seal=mat('Seal',(.75,.80,.82),.35);liquid=mat('Liquid',(.10,.40,.55),.23,.50)
    contact=UsdShade.Material.Define(stage,'/InfusionBottle/Looks/Contact');ma=UsdPhysics.MaterialAPI.Apply(contact.GetPrim());ma.CreateStaticFrictionAttr(.85);ma.CreateDynamicFrictionAttr(.65);ma.CreateRestitutionAttr(0.)
    def collision(p):
        UsdPhysics.CollisionAPI.Apply(p);p.AddAppliedSchema('PhysxCollisionAPI');p.CreateAttribute('physxCollision:contactOffset',Sdf.ValueTypeNames.Float).Set(.0005);p.CreateAttribute('physxCollision:restOffset',Sdf.ValueTypeNames.Float).Set(0.)
        UsdGeom.Imageable(p).CreateVisibilityAttr('invisible');UsdGeom.Imageable(p).CreatePurposeAttr('guide');UsdShade.MaterialBindingAPI.Apply(p).Bind(contact,UsdShade.Tokens.strongerThanDescendants,'physics')
    def mesh_prim(path,m,material=None,solid=False):
        p=UsdGeom.Mesh.Define(stage,path);p.CreatePointsAttr(m.vertices.tolist());p.CreateFaceVertexCountsAttr([3]*len(m.faces));p.CreateFaceVertexIndicesAttr(m.faces.reshape(-1).tolist());p.CreateSubdivisionSchemeAttr('none')
        p.CreateNormalsAttr(m.vertex_normals.tolist());p.SetNormalsInterpolation('vertex')
        if material:UsdShade.MaterialBindingAPI.Apply(p.GetPrim()).Bind(material)
        if solid:collision(p.GetPrim());UsdPhysics.MeshCollisionAPI.Apply(p.GetPrim()).CreateApproximationAttr('convexHull')
        return p
    mesh_prim('/InfusionBottle/IntegralBodyAndRing',mesh,plastic)
    def cylinder(name,radius,height,z,material=None,solid=False):
        p=UsdGeom.Cylinder.Define(stage,'/InfusionBottle/'+name);p.CreateAxisAttr('Z');p.CreateRadiusAttr(radius);p.CreateHeightAttr(height);UsdGeom.Xformable(p).AddTranslateOp().Set(Gf.Vec3d(0,0,z))
        if material:UsdShade.MaterialBindingAPI.Apply(p.GetPrim()).Bind(material)
        if solid:collision(p.GetPrim())
    cylinder('Cap',.013,.010,.078,cap);cylinder('Seal',.010,.0015,.08375,seal)
    cylinder('Liquid',.020,.076,-.004,liquid)
    belly=trimesh.creation.cylinder(radius=.023,height=.095,sections=96);belly.vertices[:,1]=np.clip(belly.vertices[:,1],-.021,.021);belly.apply_translation((0,0,-.0005))
    mesh_prim('/InfusionBottle/Collisions/Body',belly,solid=True)
    shoulder=profile_mesh([(.047,.023),(.064,.011)],96);shoulder.vertices[:,1]=np.clip(shoulder.vertices[:,1],-.021,.021)
    mesh_prim('/InfusionBottle/Collisions/Shoulder',shoulder,solid=True)
    cylinder('Collisions/Neck',.011,.012,.070,solid=True);cylinder('Collisions/Cap',.013,.0115,.07875,solid=True)
    # Ring collision follows its centreline; never use a filled convex hull here.
    angles=np.linspace(0,2*math.pi,33)
    ring_points=[Gf.Vec3d(.0195*math.cos(a),0,-.070+.0195*math.sin(a)) for a in angles]
    for i,(a,b) in enumerate(zip(ring_points,ring_points[1:])):
        p=UsdGeom.Capsule.Define(stage,f'/InfusionBottle/Collisions/RingSegment_{i:02d}');p.CreateAxisAttr('Z');p.CreateRadiusAttr(.0025);p.CreateHeightAttr((b-a).GetLength())
        xf=UsdGeom.Xformable(p);xf.AddTranslateOp().Set((a+b)*.5);q=Gf.Rotation(Gf.Vec3d(0,0,1),(b-a).GetNormalized()).GetQuat();xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(q);collision(p.GetPrim())
    label=Image.new('RGB',(768,512),(241,247,247));draw=ImageDraw.Draw(label);font=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc',75)
    draw.rectangle((0,0,768,90),fill=(16,117,131));draw.text((384,195),'输液瓶',font=font,fill=(15,89,98),anchor='mm');draw.text((384,305),'INFUSION',font=font,fill=(15,89,98),anchor='mm');draw.text((384,420),'DEMO',font=font,fill=(70,105,110),anchor='mm');label.save(folder/'infusion_label.png')
    lm=mat('Label',(1,1,1),.7);shader=UsdShade.Shader(stage.GetPrimAtPath('/InfusionBottle/Looks/Label/Shader'))
    tex=UsdShade.Shader.Define(stage,'/InfusionBottle/Looks/Label/Texture');tex.CreateIdAttr('UsdUVTexture');tex.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath('./infusion_label.png'));tex.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB');tex.CreateOutput('rgb',Sdf.ValueTypeNames.Float3)
    uv=UsdShade.Shader.Define(stage,'/InfusionBottle/Looks/Label/UV');uv.CreateIdAttr('UsdPrimvarReader_float2');uv.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st');uv.CreateOutput('result',Sdf.ValueTypeNames.Float2);tex.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(),'result');shader.GetInput('diffuseColor').ConnectToSource(tex.ConnectableAPI(),'rgb')
    theta=np.linspace(math.pi/2-.8,math.pi/2+.8,33);points=[];uvs=[]
    for z,v in [(-.028,0),(.028,1)]:
        for i,a in enumerate(theta):points.append((.0233*math.cos(a),min(.0213,.0233*math.sin(a)),z));uvs.append((i/32,v))
    faces=[(i,i+1,i+34,i+33) for i in range(32)]
    p=UsdGeom.Mesh.Define(stage,'/InfusionBottle/Label');p.CreatePointsAttr(points);p.CreateFaceVertexCountsAttr([4]*32);p.CreateFaceVertexIndicesAttr([x for f in faces for x in f]);p.CreateSubdivisionSchemeAttr('none');p.CreateDoubleSidedAttr(True)
    UsdGeom.PrimvarsAPI(p).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,UsdGeom.Tokens.vertex).Set(uvs);UsdShade.MaterialBindingAPI.Apply(p.GetPrim()).Bind(lm)
    for name,z in [('HeadGraspFrame',.076),('RingFrame',-.070)]:
        UsdGeom.Xformable(UsdGeom.Xform.Define(stage,'/InfusionBottle/'+name)).AddTranslateOp().Set(Gf.Vec3d(0,0,z))
    stage.GetRootLayer().customLayerData={'integralRing':True,'ringOuterDiameterM':.044,'ringInnerDiameterM':.034,'massIsEstimate':True}
    stage.GetRootLayer().Save();os.replace(temporary,target)
    return target,PARAMETERS

if __name__=='__main__':
    root=Path(__file__).resolve().parents[1];path,parameters=build_asset(root);print('INTEGRAL_INFUSION_BOTTLE_BUILT',path,json.dumps(parameters),flush=True)
