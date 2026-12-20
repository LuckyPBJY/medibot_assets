"""Compose four furnished wards and a shared pharmacy from the reviewed ward USD.

The source ward is read-only. References retain its furniture, patient pose,
materials and compound collisions. All structural floor contact is one mesh.
"""
from pathlib import Path
import hashlib,json,math,os
import isaacsim
from pxr import Usd,UsdGeom,UsdShade,UsdPhysics,Sdf,Gf
import numpy as np
from PIL import Image,ImageDraw,ImageFont

ROOT=Path(__file__).resolve().parents[1]
SOURCE=ROOT/'standard_patient_ward.usdc'
TARGET=ROOT/'hospital_floor.usdc'
OUT=ROOT/'floor_output'
WARD_SPECS=[('Ward_01',(-3.5,4.6),-90),('Ward_02',(3.5,4.6),-90),
            ('Ward_03',(-3.5,-4.6),90),('Ward_04',(3.5,-4.6),90)]

def matrix(xyz=(0,0,0),degrees=0):
    a=math.radians(degrees);m=np.eye(4);m[:3,:3]=[[math.cos(a),-math.sin(a),0],[math.sin(a),math.cos(a),0],[0,0,1]];m[:3,3]=xyz
    return m

def set_matrix(prim,m):
    xf=UsdGeom.Xformable(prim);xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(Gf.Matrix4d(np.array(m).T.tolist()))

def adjust(prim,m):
    xf=UsdGeom.Xformable(prim);old=xf.GetOrderedXformOps()
    op=xf.AddTransformOp(opSuffix='floorAdjustment');op.Set(Gf.Matrix4d(np.array(m).T.tolist()))
    xf.SetXformOpOrder([op,*old])

def reference(stage,path,name):
    prim=stage.DefinePrim(path,'Xform');prim.GetReferences().AddReference('./standard_patient_ward.usdc','/World/'+name)
    # Subtree references cannot retain outbound material targets automatically.
    # Re-author them in this floor's namespace, including the physics material.
    original=_SOURCE_STAGE.GetPrimAtPath('/World/'+name)
    for child in Usd.PrimRange(original):
        target=stage.GetPrimAtPath(path+str(child.GetPath())[len(str(original.GetPath())):])
        for rel in child.GetRelationships():
            targets=[]
            for item in rel.GetTargets():
                text=str(item)
                if item.HasPrefix(original.GetPath()):text=path+text[len(str(original.GetPath())):]
                targets.append(Sdf.Path(text))
            if targets:target.CreateRelationship(rel.GetName(),custom=rel.IsCustom()).SetTargets(targets)
    return prim

def material(stage,name,color,rough=.5,metal=0,opacity=1):
    m=UsdShade.Material.Define(stage,'/World/FloorMaterials/'+name)
    shader=UsdShade.Shader.Define(stage,m.GetPath().AppendChild('Shader'));shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(rough)
    shader.CreateInput('metallic',Sdf.ValueTypeNames.Float).Set(metal)
    shader.CreateInput('opacity',Sdf.ValueTypeNames.Float).Set(opacity)
    m.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface');return m

def box(stage,path,center,size,mat,collision=True):
    shape=UsdGeom.Cube.Define(stage,path);shape.CreateSizeAttr(1)
    xf=UsdGeom.Xformable(shape);xf.AddTranslateOp().Set(Gf.Vec3d(*center));xf.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(mat)
    if collision:
        UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
        shape.GetPrim().AddAppliedSchema('PhysxCollisionAPI')
        shape.GetPrim().CreateAttribute('physxCollision:contactOffset',Sdf.ValueTypeNames.Float).Set(.0005)
        shape.GetPrim().CreateAttribute('physxCollision:restOffset',Sdf.ValueTypeNames.Float).Set(0.)
    return shape.GetPrim()

def floor_mesh(stage,path,z0,z1,mat):
    # Four adjoining tiles form a single closed, watertight concave solid.
    tiles=[(-7.2,7.2,-8.1,-3.5),(-7.2,7.2,-3.5,3.5),(-7.2,7.2,3.5,8.1),(7.2,13.8,-3.5,3.5)]
    outline=[(-7.2,-8.1),(7.2,-8.1),(7.2,-3.5),(13.8,-3.5),(13.8,3.5),(7.2,3.5),(7.2,8.1),(-7.2,8.1)]
    points=[];lookup={};faces=[]
    def index(p):
        if p not in lookup:lookup[p]=len(points);points.append(p)
        return lookup[p]
    for x0,x1,y0,y1 in tiles:
        face=[(x0,y0),(x1,y0),(x1,y1),(x0,y1)]
        faces.append([index((x,y,z1)) for x,y in face]);faces.append([index((x,y,z0)) for x,y in reversed(face)])
    # Split the long west edge at the tile boundaries to avoid T-junctions.
    outline+=[]
    for a,b in zip(outline,outline[1:]+outline[:1]):
        if a[0]==b[0]==-7.2:
            chain=[a,(-7.2,3.5),(-7.2,-3.5),b]
        else:chain=[a,b]
        for v,w in zip(chain,chain[1:]):faces.append([index((*v,z0)),index((*w,z0)),index((*w,z1)),index((*v,z1))])
    mesh=UsdGeom.Mesh.Define(stage,path);mesh.CreatePointsAttr(points);mesh.CreateFaceVertexCountsAttr([4]*len(faces));mesh.CreateFaceVertexIndicesAttr([i for f in faces for i in f]);mesh.CreateSubdivisionSchemeAttr('none')
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat);UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr('none')
    mesh.GetPrim().AddAppliedSchema('PhysxCollisionAPI')
    mesh.GetPrim().CreateAttribute('physxCollision:contactOffset',Sdf.ValueTypeNames.Float).Set(.0005)
    mesh.GetPrim().CreateAttribute('physxCollision:restOffset',Sdf.ValueTypeNames.Float).Set(0.)
    return mesh

def sign(stage,path,text,center,width,height,degrees=0):
    texdir=ROOT/'textures/floor';texdir.mkdir(parents=True,exist_ok=True)
    filename=path.split('/')[-1]+'.png';image=Image.new('RGB',(1024,256),(20,105,107))
    draw=ImageDraw.Draw(image);font=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc',62)
    draw.text((512,128),text,font=font,fill='white',anchor='mm');image.save(texdir/filename)
    mat=UsdShade.Material.Define(stage,'/World/FloorMaterials/'+path.split('/')[-1])
    shader=UsdShade.Shader.Define(stage,mat.GetPath().AppendChild('Surface'));shader.CreateIdAttr('UsdPreviewSurface');shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.7)
    texture=UsdShade.Shader.Define(stage,mat.GetPath().AppendChild('Texture'));texture.CreateIdAttr('UsdUVTexture');texture.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath('./textures/floor/'+filename));texture.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB');texture.CreateOutput('rgb',Sdf.ValueTypeNames.Float3)
    reader=UsdShade.Shader.Define(stage,mat.GetPath().AppendChild('UV'));reader.CreateIdAttr('UsdPrimvarReader_float2');reader.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st');reader.CreateOutput('result',Sdf.ValueTypeNames.Float2)
    texture.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(),'result');shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).ConnectToSource(texture.ConnectableAPI(),'rgb');mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
    # Vertical sign, local normal -Y; rotate around Z to face the corridor.
    mesh=UsdGeom.Mesh.Define(stage,path);mesh.CreatePointsAttr([(-width/2,0,-height/2),(width/2,0,-height/2),(width/2,0,height/2),(-width/2,0,height/2)]);mesh.CreateFaceVertexCountsAttr([4]);mesh.CreateFaceVertexIndicesAttr([0,1,2,3]);mesh.CreateSubdivisionSchemeAttr('none');mesh.CreateDoubleSidedAttr(True)
    UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,UsdGeom.Tokens.faceVarying).Set([(0,0),(1,0),(1,1),(0,1)])
    set_matrix(mesh.GetPrim(),matrix(center,degrees));UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)

def main():
    global _SOURCE_STAGE
    OUT.mkdir(exist_ok=True);source=Usd.Stage.Open(str(SOURCE));_SOURCE_STAGE=source;sha=hashlib.sha256(SOURCE.read_bytes()).hexdigest()
    temporary=TARGET.with_name('.hospital_floor_build.usdc')
    if temporary.exists():temporary.unlink()
    stage=Usd.Stage.CreateNew(str(temporary));world=UsdGeom.Xform.Define(stage,'/World');stage.SetDefaultPrim(world.GetPrim());UsdGeom.SetStageUpAxis(stage,'Z');UsdGeom.SetStageMetersPerUnit(stage,1);stage.SetTimeCodesPerSecond(240)
    reference(stage,'/World/_materials','_materials')
    stage.DefinePrim('/World/InteractionPhysics','Scope');p=stage.DefinePrim('/World/InteractionPhysics/ContactMaterial','Material');p.GetReferences().AddReference('./standard_patient_ward.usdc','/World/InteractionPhysics/ContactMaterial')
    physics=UsdPhysics.Scene.Define(stage,'/World/PhysicsScene');physics.CreateGravityDirectionAttr(Gf.Vec3f(0,0,-1));physics.CreateGravityMagnitudeAttr(9.81)
    physics.GetPrim().AddAppliedSchema('PhysxSceneAPI')
    physics.GetPrim().CreateAttribute('physxScene:solverType',Sdf.ValueTypeNames.Token).Set('TGS')
    physics.GetPrim().CreateAttribute('physxScene:enableCCD',Sdf.ValueTypeNames.Bool).Set(True)
    physics.GetPrim().CreateAttribute('physxScene:timeStepsPerSecond',Sdf.ValueTypeNames.UInt).Set(240)
    mats={k:material(stage,k,c,rough,metal) for k,c,rough,metal in [('wall',(.76,.80,.79),.85,0),('floor',(.40,.46,.47),.75,0),('ceiling',(.86,.87,.85),.85,0),('teal',(.025,.25,.26),.5,0),('white',(.8,.82,.8),.55,0),('metal',(.46,.49,.52),.3,.85),('wood',(.54,.37,.20),.5,0)]}
    floor_mesh(stage,'/World/Structure/Floor',-.18,0,mats['floor']);floor_mesh(stage,'/World/Structure/Ceiling',3.10,3.26,mats['ceiling'])
    stock=[p.GetName() for p in source.GetDefaultPrim().GetChildren() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    assert len(stock)==126,len(stock)
    storage_prefix=('Rack_','LockableMedicineCabinet','Cabinet_shelf','Medicine_carton','Cabinet_medicine','Oral_bottle','Stored_IV_bottle')
    common_skip={'Floor','Corridor_floor','Ceiling','Exterior_sky','PhysicsScene','env_light','Ward_walkthrough','Medication_header'}
    from hospital_floor_appearance import apply as apply_appearance
    from hospital_floor_infusion import build_asset
    infusion_asset,infusion_parameters=build_asset(ROOT)
    rooms=[]
    for name,center,angle in WARD_SPECS:
        ward=stage.DefinePrim('/World/'+name,'Xform')
        ward.GetReferences().AddReference('./standard_patient_ward.usdc','/World');set_matrix(ward,matrix((*center,0),angle))
        removed=[]
        for child in list(ward.GetChildren()):
            n=child.GetName()
            if n in common_skip or n in stock or n.startswith(storage_prefix) or child.GetTypeName()=='Camera' or n.startswith(('_01_','_02_','_03_','_04_','_05_','_06_','_07_')):
                child.SetActive(False);removed.append(n)
        if name in ['Ward_02','Ward_03']:stage.GetPrimAtPath('/World/'+name+'/Medication_wall').SetActive(False)
        # Park the open door flush against the room-side wall; keep hallway clear.
        delta=matrix((3.10,-.55,1.12),90)@matrix((-3.68,1.17,-1.12))
        for n in ['Open_door_leaf','Door_handle','Door_view_panel']:adjust(stage.GetPrimAtPath('/World/'+name+'/'+n),delta)
        for n in ['Entry_sanitizer','Sanitizer_label']:adjust(stage.GetPrimAtPath('/World/'+name+'/'+n),matrix((0,1.13,0)))
        for n,dy in [('Door_jamb',-.04),('Door_jamb_001',.04)]:adjust(stage.GetPrimAtPath('/World/'+name+'/'+n),matrix((0,dy,0)))
        # Same reusable bottle as pharmacy stock, naturally seated on the left hook.
        for old_name in ['IV_bottle_body','IV_bottle_solution','IV_inverted_neck','IV_rubber_stop','IV_bottle_hanger','IV_bottle_label','IV_solution_label']:
            stage.GetPrimAtPath('/World/'+name+'/'+old_name).SetActive(False)
        hanging=stage.DefinePrim('/World/'+name+'/ActiveInfusionBottle','Xform')
        hanging.GetReferences().AddReference('./assets/infusion_bottle/infusion_bottle.usdc','/InfusionBottle')
        pose=np.eye(4);pose[:3,:3]=np.array([[0,1,0],[1,0,0],[0,0,-1]]);pose[:3,3]=[-.15,1.94,.8443];set_matrix(hanging,pose)
        # Cap tip is now .7598 m. Shift chamber/spike down, keep the patient endpoint.
        for connector in ['Drip_spike','Drip_chamber','Chamber_fluid','IV_line_clamp']:
            adjust(stage.GetPrimAtPath('/World/'+name+'/'+connector),matrix((0,0,-.0772)))
        for meshprim in Usd.PrimRange(stage.GetPrimAtPath('/World/'+name+'/Infusion_line')):
            if not meshprim.IsA(UsdGeom.Mesh):continue
            mesh=UsdGeom.Mesh(meshprim);points=np.array(mesh.GetPointsAttr().Get(),dtype=float)
            local=np.array(UsdGeom.XformCache().GetLocalToWorldTransform(meshprim)).T
            ward_matrix=np.array(UsdGeom.XformCache().GetLocalToWorldTransform(ward)).T
            relative=np.linalg.inv(ward_matrix)@local
            vertices=points@relative[:3,:3].T+relative[:3,3]
            vertices[:,2]-=.0772*np.clip((vertices[:,2]-.66)/.115,0,1)
            inv=np.linalg.inv(relative);mesh.GetPointsAttr().Set((vertices@inv[:3,:3].T+inv[:3,3]).tolist())
        appearance=apply_appearance(stage,source,'/World/'+name,len(rooms),material)
        T=matrix((*center,0),angle);door=(T@np.array([3.3,-1.85,0,1]))[:3]
        sign(stage,'/World/Signs/'+name,name.replace('Ward_','病房 ')+'  /  '+name.upper().replace('_',' '),(float(door[0]),1.19 if center[1]>0 else -1.19,2.52),1.15,.28,0 if center[1]>0 else 180)
        rooms.append({'path':'/World/'+name,'center_xy_m':center,'rotation_deg':angle,'door_center_xy_m':door[:2].tolist(),'door_clear_width_m':1.30,'source_prims_removed':removed,'appearance':appearance})
    # Corridor entrance at west and pharmacy at east. Shared ward end walls serve
    # the outer portions of the pharmacy's west wall, avoiding duplicate solids.
    box(stage,'/World/Structure/WestCorridorEnd',(-7.0,0,1.55),(.2,2.4,3.1),mats['wall'])
    box(stage,'/World/Structure/PharmacyEast',(13.7,0,1.55),(.2,7.0,3.1),mats['wall'])
    for y in [-3.4,3.4]:box(stage,'/World/Structure/PharmacySide_'+str(y).replace('-','m').replace('.','_'),(10.4,y,1.55),(6.8,.2,3.1),mats['wall'])
    for y in [-1.,1.]:box(stage,'/World/Structure/PharmacyDoorPier_'+str(y).replace('-','m').replace('.','_'),(7.0,y,1.55),(.2,.4,3.1),mats['wall'])
    box(stage,'/World/Structure/PharmacyDoorHeader',(7,0,2.725),(.2,1.6,.75),mats['wall'])
    sign(stage,'/World/Signs/Pharmacy','药房 / PHARMACY',(6.88,0,2.62),1.5,.3,-90)
    sign(stage,'/World/Signs/CorridorWest','住院楼层 / INPATIENT FLOOR',(-6.88,0,2.55),1.8,.3,90)
    # Teal protective wall strips along the hall, split around every doorway.
    for side in [-1,1]:
        gaps=sorted((r['door_center_xy_m'][0]-.72,r['door_center_xy_m'][0]+.72) for r in rooms if r['center_xy_m'][1]*side>0)
        cursor=-6.9;index=0
        for a,b in [*gaps,(6.9,6.9)]:
            if a>cursor:box(stage,f'/World/Corridor/Protection_{side}_{index}'.replace('Protection_-','Protection_m'),((cursor+a)/2,side*1.185,.68),(a-cursor,.025,.12),mats['teal'])
            cursor=b;index+=1
    # Pharmacy cabinets retain the source cabinet's detailed 98 cm housing.
    cabinets=[];stock_items=[];cache=UsdGeom.BBoxCache(0,['default','render'])
    cartons=sorted(n for n in stock if 'carton' in n);bottles=sorted(n for n in stock if 'bottle' in n)
    assert len(cartons)==72 and len(bottles)==54
    housing=['LockableMedicineCabinet_'+n for n in ['back','plinth','side','side_001']]
    selected_cartons=[cartons[i] for i in np.linspace(0,len(cartons)-1,16,dtype=int)]
    selected_bottles=[bottles[i] for i in np.linspace(0,len(bottles)-1,16,dtype=int)]
    specs=[]
    for i,((x,y),angle) in enumerate([((9.1,3.),180),((11.1,3.),180),((9.1,-3.),0),((11.1,-3.),0)]):
        names=[]
        for j in range(4):
            pair=[selected_cartons[i*4+j],selected_bottles[i*4+j]]
            names.extend(pair if i%2==0 else reversed(pair))
        specs.append(('Cabinet_'+chr(65+i),(x,y),angle,names))
    for label,(x,y),angle,names in specs:
        path='/World/Pharmacy/'+label;cab=stage.DefinePrim(path,'Xform');T=matrix((x,y,0),angle)@matrix((-2.05,3.02,0));set_matrix(cab,T)
        for name in housing:reference(stage,path+'/'+name,name)
        box(stage,path+'/RearTopTrim',(2.05,-3.285,.968),(1.67,.04,.024),mats['white'])
        box(stage,path+'/MedicineSurface',(2.05,-3.02,.488),(1.605,.515,.024),mats['white'])
        for dx in [-.405,.405]:
            suffix='Left' if dx<0 else 'Right';box(stage,path+'/LowerDoor_'+suffix,(2.05+dx,-2.756,.27),(.79,.025,.4),mats['white'])
            box(stage,path+'/LowerHandle_'+suffix,(2.05+dx,-2.734,.35),(.13,.018,.018),mats['metal'])
        cabinets.append({'path':path,'center_xy_m':[x,y],'height_limit_m':1.,'surface_top_m':.5,'front_y_m':math.copysign(2.74,y)})
        widths=[.046 if 'bottle' in n else float(cache.ComputeWorldBound(source.GetPrimAtPath('/World/'+n)).ComputeAlignedBox().GetSize()[0]) for n in names]
        occupied=sum(widths)+.15*(len(names)-1)
        assert occupied<1.405,'Leave at least 10 cm at either cabinet side'
        cursor=x-occupied/2
        for k,name in enumerate(names):
            dest_x=cursor+widths[k]/2;cursor+=widths[k]+.15
            parent=UsdGeom.Xform.Define(stage,'/World/Pharmacy/Stock/'+name)
            is_bottle='bottle' in name
            if is_bottle:
                # Cap projects 20 mm over the front; full cylindrical belly remains supported.
                pose=np.eye(4);pose[:3,:3]=np.array([[1,0,0],[0,0,-1],[0,1,0]]) if y>0 else np.array([[-1,0,0],[0,0,1],[0,1,0]])
                pose[:3,3]=[dest_x,math.copysign(2.807,y),.5216]
                set_matrix(parent.GetPrim(),pose)
                body=stage.DefinePrim(str(parent.GetPath())+'/Body','Xform');body.GetReferences().AddReference('./assets/infusion_bottle/infusion_bottle.usdc','/InfusionBottle')
            else:
                src=source.GetPrimAtPath('/World/'+name);bounds=cache.ComputeWorldBound(src).ComputeAlignedBox();lo=np.array(bounds.GetMin());hi=np.array(bounds.GetMax());center=(lo+hi)/2
                target=np.array([dest_x,math.copysign(2.7575+(hi[2]-lo[2])/2,y),.5006+(hi[1]-lo[1])/2])
                rotation=np.eye(4);rotation[:3,:3]=np.array([[1,0,0],[0,0,-1],[0,1,0]]) if y>0 else np.array([[-1,0,0],[0,0,1],[0,1,0]])
                set_matrix(parent.GetPrim(),matrix(target)@rotation@matrix(-center))
                body=reference(stage,str(parent.GetPath())+'/Body',name)
            cache.Clear();drug_box=cache.ComputeWorldBound(body).ComputeAlignedBox();target=np.array(drug_box.GetMidpoint())
            stock_items.append({'path':str(body.GetPath()),'source_name':name,'cabinet':path,'target_bbox_center_m':target.tolist(),'initial_bottom_m':.5006,'type':'bottle' if is_bottle else 'carton',
                                'pose':'horizontal_head_out' if is_bottle else 'lying_long_face','integral_ring':is_bottle})
        sign(stage,'/World/Signs/'+label,'混合药品 '+label[-1]+' / 台面 50 cm',(x,math.copysign(3.245,y),.82),1.1,.14,0 if y>0 else 180)
    # A complete handwash station, retaining the original ward's dimensions.
    hygiene=UsdGeom.Xform.Define(stage,'/World/Pharmacy/Handwash');set_matrix(hygiene.GetPrim(),matrix((13.3,1.35,0),180)@matrix((2.89,1.25,0)))
    hygiene_names=[p.GetName() for p in source.GetDefaultPrim().GetChildren() if p.GetName().startswith(('Sink_','Handwash_','Soap_','Paper_towel','Hygiene_sign','Gooseneck_tap','Tap_lever'))]
    for name in hygiene_names:reference(stage,str(hygiene.GetPath())+'/'+name,name)
    # Ceiling panels in the shared corridor/pharmacy; source ward lighting retained.
    from pxr import UsdLux
    dome=UsdLux.DomeLight.Define(stage,'/World/Lighting/Ambient');dome.CreateIntensityAttr(120)
    light_positions=[(x,0,12000) for x in [-5,-2,1,4]]+[(x,y,20000) for x in [9,12] for y in [-1.5,1.5]]
    for i,(x,y,intensity) in enumerate(light_positions):
        light=UsdLux.RectLight.Define(stage,f'/World/Lighting/Ceiling_{i}');light.CreateWidthAttr(1.2);light.CreateHeightAttr(.6);light.CreateIntensityAttr(intensity);light.CreateNormalizeAttr(True)
        UsdGeom.Xformable(light).AddTranslateOp().Set(Gf.Vec3d(x,y,3.04))
        box(stage,f'/World/Lighting/Fixture_{i}',(x,y,3.065),(1.25,.65,.035),mats['white'],False)
    stage.GetRootLayer().customLayerData={'sourceWardSha256':sha,'purpose':'4 furnished wards, 1 shared pharmacy, common corridor','medicineSupportHeightM':.5,'pharmacyCabinetHeightLimitM':1.}
    stage.GetRootLayer().Save();os.replace(temporary,TARGET);assert hashlib.sha256(SOURCE.read_bytes()).hexdigest()==sha
    layout={'scene':str(TARGET),'source_ward':str(SOURCE),'source_ward_sha256':sha,'scene_sha256':hashlib.sha256(TARGET.read_bytes()).hexdigest(),'units':'metres, Z-up, floor=0',
            'rooms':rooms,'corridor':{'wall_to_wall_width_m':2.4,'clear_width_at_protection_m':2.345,'x_limits_m':[-6.9,6.9]},'pharmacy':{'interior_xy_m':[[7.1,-3.3],[13.6,3.3]],'door_center_xy_m':[7.,0.],'door_width_m':1.6,'cabinets':cabinets,'stock':stock_items},
            'robot_start_xy_m':[0.,0.],'ceiling_path':'/World/Structure/Ceiling','medicine_count':len(stock_items),'carton_count':sum(p['type']=='carton' for p in stock_items),'bottle_count':sum(p['type']=='bottle' for p in stock_items),'source_medicine_count':len(stock),'front_row_edge_gap_m':.15,
            'notes':['Ward doors parked open against room-side wall; sanitizer moved clear of parked leaf.','Shared middle partition authored once.','All pharmacy stock on 50 cm surfaces, in one mixed front row per cabinet, 15 cm clear edge spacing.','Original single-room USD unchanged.']}
    (OUT/'layout.json').write_text(json.dumps(layout,indent=2)+'\n');print('HOSPITAL_FLOOR_BUILT',len(rooms),'wards',len(cabinets),'cabinets',len(stock_items),'medicines',flush=True)

if __name__=='__main__':main()
