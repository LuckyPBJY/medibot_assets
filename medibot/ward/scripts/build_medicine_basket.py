"""Reference-video white medicine basket, metre units, open compound collisions."""
from pathlib import Path
import os,json,hashlib,math
import xml.etree.ElementTree as ET
import numpy as np,trimesh
import isaacsim
from pxr import Usd,UsdGeom,UsdPhysics,UsdShade,Sdf,Gf
R=Path(__file__).resolve().parents[2];D=R/'assets/medicine_basket'
PARAM={'length_m':.19,'width_m':.13,'total_height_m':.16,'body_height_m':.105,'handle_height_m':.055,'handle_outer_width_m':.10,'bottom_thickness_m':.003,'wall_thickness_m':.0025,'handle_depth_m':.009,'handle_band_m':.003,'reconstruction_revision':2,'handle_side_y_m':-.0605,'bottom_length_m':.154,'bottom_width_m':.094,'bottom_hole_pitch_m':.008,'bottom_hole_radius_m':.0022,'bottom_blank_radius_m':.012,'estimated_mass_kg':.12}

def outline(l,w,r,n=12):
    points=[]
    for cx,cy,start in [(l/2-r,w/2-r,0),(-l/2+r,w/2-r,90),(-l/2+r,-w/2+r,180),(l/2-r,-w/2+r,270)]:
        for a in np.linspace(start,start+90,n+1):
            a=math.radians(a);points.append([cx+r*math.cos(a),cy+r*math.sin(a)])
    return np.array(points)

def prism(poly,z0,z1):
    n=len(poly);vertices=np.vstack([np.c_[poly,np.full(n,z0)],np.c_[poly,np.full(n,z1)]])
    faces=[]
    for i in range(1,n-1):faces.extend([(0,i+1,i),(n,n+i,n+i+1)])
    for i in range(n):
        j=(i+1)%n;faces.extend([(i,j,n+j),(i,n+j,n+i)])
    m=trimesh.Trimesh(vertices,faces,process=True);m.fix_normals();return m

def wall_quad(a,b,ia,ib,z0,z1):
    return prism(np.array([a,b,ib,ia]),z0,z1)

PROFILE=np.array([[0,.154,.094,.045],[.003,.154,.094,.045],[.006,.161,.101,.048],[.014,.168,.108,.052],[.038,.175,.115,.055],[.075,.184,.124,.060],[.100,.189,.129,.063],[.105,.190,.130,.064]])
def cross_section(z):
    dimensions=[np.interp(z,PROFILE[:,0],PROFILE[:,i]) for i in range(1,4)]
    return outline(*dimensions)


def band(z0,z1):
    o0=cross_section(z0);o1=cross_section(z1);i0=o0.copy();i1=o1.copy()
    # A radial inset gives a thin moulded band; every piece remains convex.
    for out,inside in [(o0,i0),(o1,i1)]:inside[:]=out*(1-.0025/np.linalg.norm(out,axis=1)[:,None])
    meshes=[]
    for i in range(len(o0)):
        j=(i+1)%len(o0)
        v=np.array([[*o0[i],z0],[*o0[j],z0],[*i0[j],z0],[*i0[i],z0],[*o1[i],z1],[*o1[j],z1],[*i1[j],z1],[*i1[i],z1]])
        # Eight points define a slightly tapered, closed wall segment.
        meshes.append(trimesh.convex.convex_hull(v))
    return meshes

def arc_path(n=96):
    p=cross_section(.105);closed=np.vstack([p,p[0]]);length=np.linalg.norm(np.diff(closed,axis=0),axis=1);c=np.r_[0,np.cumsum(length)];s=np.linspace(0,c[-1],n,endpoint=False)
    return np.c_[np.interp(s,c,closed[:,0]),np.interp(s,c,closed[:,1])]

def make_handle():
    # Side-mounted half-oval loop visible in the reference video. It does not
    # bridge the basket interior: its plane is XZ along the negative-Y side.
    theta=np.linspace(math.pi,0,49)
    outer=np.c_[.050*np.cos(theta),.105+.055*np.sin(theta)]
    inner=np.c_[.047*np.cos(theta),.105+.052*np.sin(theta)]
    pieces=[]
    for i in range(len(theta)-1):
        q=np.array([outer[i],outer[i+1],inner[i+1],inner[i]])
        m=prism(q,-.065,-.056)
        m.vertices=m.vertices[:,[0,2,1]];m.fix_normals();pieces.append(m)
    return pieces

def curved_rib(fraction):
    zs=np.array([.002,.004,.006,.010,.014,.025,.038,.055,.075,.090,.093])
    loops=[]
    for z in zs:
        path=cross_section(z);closed=np.vstack([path,path[0]])
        d=np.r_[0,np.cumsum(np.linalg.norm(np.diff(closed,axis=0),axis=1))];at=fraction*d[-1]
        point=np.array([np.interp(at,d,closed[:,j]) for j in [0,1]])
        delta=.00005*d[-1]
        plus=np.array([np.interp((at+delta)%d[-1],d,closed[:,j]) for j in [0,1]])
        minus=np.array([np.interp((at-delta)%d[-1],d,closed[:,j]) for j in [0,1]])
        tangent=plus-minus;tangent/=np.linalg.norm(tangent);normal=np.array([tangent[1],-tangent[0]])
        # Oval section makes the rounded moulded ribs seen in the side views.
        loop=[]
        for angle in np.linspace(0,2*math.pi,12,endpoint=False):
            xy=point-.00125*normal+.0017*math.cos(angle)*tangent+.00125*math.sin(angle)*normal
            loop.append([*xy,z])
        loops.append(loop)
    vertices=np.array(loops).reshape(-1,3);faces=[]
    for row in range(len(zs)-1):
        for j in range(12):
            a=row*12+j;b=row*12+(j+1)%12;c=(row+1)*12+(j+1)%12;d=(row+1)*12+j;faces.extend([(a,b,c),(a,c,d)])
    for j in range(1,11):faces.extend([(0,j+1,j),((len(zs)-1)*12,(len(zs)-1)*12+j,(len(zs)-1)*12+j+1)])
    m=trimesh.Trimesh(vertices,faces,process=True);m.fix_normals()
    collisions=[trimesh.convex.convex_hull(np.array(loops)[a:b+1].reshape(-1,3)) for a,b in [(0,4),(4,8),(8,10)]]
    return m,collisions


def add_side_label(stage):
    from PIL import Image,ImageDraw,ImageFont
    image=Image.new('RGB',(1024,600),(238,241,240));draw=ImageDraw.Draw(image)
    font='/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
    # Approximate the flower mark and clearly visible lettering in the video.
    for a in np.linspace(0,2*math.pi,8,endpoint=False):
        cx=512+55*math.cos(a);cy=130+55*math.sin(a);draw.ellipse((cx-40,cy-40,cx+40,cy+40),outline=(25,30,29),width=10)
    draw.text((512,340),'CECILY',font=ImageFont.truetype(font,125),anchor='mm',fill=(20,27,26))
    draw.text((512,480),'P A R I S',font=ImageFont.truetype(font,52),anchor='mm',fill=(25,31,30));image.save(D/'side_label.png')
    material=UsdShade.Material.Define(stage,'/MedicineBasket/Looks/SideLabel');shader=UsdShade.Shader.Define(stage,str(material.GetPath())+'/Shader');shader.CreateIdAttr('UsdPreviewSurface');shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.5)
    tex=UsdShade.Shader.Define(stage,str(material.GetPath())+'/Texture');tex.CreateIdAttr('UsdUVTexture');tex.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath('./side_label.png'));tex.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB');tex.CreateOutput('rgb',Sdf.ValueTypeNames.Float3)
    uv=UsdShade.Shader.Define(stage,str(material.GetPath())+'/UV');uv.CreateIdAttr('UsdPrimvarReader_float2');uv.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st');uv.CreateOutput('result',Sdf.ValueTypeNames.Float2);tex.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(),'result');shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(),'rgb');material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
    # Solid print panel bridging the ribs on the side opposite the handle.
    z0,z1=.052,.080;y0=float(cross_section(z0)[:,1].max())+.00035;y1=float(cross_section(z1)[:,1].max())+.00035
    panel=UsdGeom.Mesh.Define(stage,'/MedicineBasket/SideLabel');panel.CreatePointsAttr([[-.023,y0,z0],[.023,y0,z0],[.023,y1,z1],[-.023,y1,z1]]);panel.CreateFaceVertexCountsAttr([4]);panel.CreateFaceVertexIndicesAttr([3,2,1,0]);panel.CreateSubdivisionSchemeAttr('none');panel.CreateDoubleSidedAttr(True)
    UsdGeom.PrimvarsAPI(panel).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,UsdGeom.Tokens.vertex).Set([(1,0),(0,0),(0,1),(1,1)]);UsdShade.MaterialBindingAPI.Apply(panel.GetPrim()).Bind(material)


def write_label_dae():
    z0,z1=.052,.080;y0=float(cross_section(z0)[:,1].max())+.00035;y1=float(cross_section(z1)[:,1].max())+.00035
    positions=f"-.023 {y0} {z0} .023 {y0} {z0} .023 {y1} {z1} -.023 {y1} {z1}"
    text=f'''<?xml version="1.0" encoding="UTF-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
<asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
<library_images><image id="PrintImage"><init_from>../side_label.png</init_from></image></library_images>
<library_effects><effect id="PrintEffect"><profile_COMMON>
<newparam sid="PrintSurface"><surface type="2D"><init_from>PrintImage</init_from></surface></newparam>
<newparam sid="PrintSampler"><sampler2D><source>PrintSurface</source></sampler2D></newparam>
<technique sid="common"><lambert><diffuse><texture texture="PrintSampler" texcoord="UVSET0"/></diffuse></lambert></technique>
</profile_COMMON></effect></library_effects>
<library_materials><material id="PrintMaterial"><instance_effect url="#PrintEffect"/></material></library_materials>
<library_geometries><geometry id="PrintGeometry"><mesh>
<source id="Positions"><float_array id="PositionsArray" count="12">{positions}</float_array><technique_common><accessor source="#PositionsArray" count="4" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
<source id="UV"><float_array id="UVArray" count="8">1 0 0 0 0 1 1 1</float_array><technique_common><accessor source="#UVArray" count="4" stride="2"><param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common></source>
<vertices id="Vertices"><input semantic="POSITION" source="#Positions"/></vertices>
<triangles count="2" material="LABEL"><input semantic="VERTEX" source="#Vertices" offset="0"/><input semantic="TEXCOORD" source="#UV" offset="1" set="0"/><p>3 3 2 2 1 1 3 3 1 1 0 0</p></triangles>
</mesh></geometry></library_geometries>
<library_visual_scenes><visual_scene id="Scene"><node id="Print"><instance_geometry url="#PrintGeometry"><bind_material><technique_common><instance_material symbol="LABEL" target="#PrintMaterial"><bind_vertex_input semantic="UVSET0" input_semantic="TEXCOORD" input_set="0"/></instance_material></technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes>
<scene><instance_visual_scene url="#Scene"/></scene></COLLADA>'''
    (D/'meshes/side_label.dae').write_text(text)


def main():
    D.mkdir(parents=True,exist_ok=True);(D/'meshes').mkdir(exist_ok=True)
    bottom=prism(outline(.154,.094,.045),0,.003)
    cache_dir=R/'analysis/medicine_basket/build_cache';cache_dir.mkdir(parents=True,exist_ok=True)
    stamp=cache_dir/'bottom_geometry.json';cache=cache_dir/'bottom.stl'
    key=hashlib.sha256(json.dumps(PARAM,sort_keys=True).encode()).hexdigest()
    if not cache.exists() or not stamp.exists() or json.loads(stamp.read_text()).get('key')!=key:
        # Small drainage holes are visual; the carrying-floor collision is solid.
        holes=[]
        def inside(x,y):
            q=np.maximum(np.abs([x,y])-[.077-.045,.047-.045],0)
            return np.linalg.norm(q)<.045-.006 and x*x+y*y>.012**2
        for row,y in enumerate(np.arange(-.038,.039,.008)):
            for x in np.arange(-.069,.070,.008)+(row%2)*.004:
                if inside(x,y):
                    h=trimesh.creation.cylinder(radius=.0022,height=.008,sections=16);h.apply_translation([x,y,.0015]);holes.append(h)
        solid=bottom.copy();cut=trimesh.util.concatenate(holes);solid.apply_scale(1000);cut.apply_scale(1000)
        perforated=trimesh.boolean.difference([solid,cut],engine='blender',use_exact=True);perforated.apply_scale(.001);perforated.merge_vertices();perforated.fix_normals()
        assert perforated.is_watertight and perforated.body_count==1
        perforated.export(cache);stamp.write_text(json.dumps({'key':key,'holes':len(holes),'watertight':True},indent=2)+'\n')
    perforated=trimesh.load(cache,force='mesh')
    collision=[('Floor',bottom)];visual=[perforated]
    for group,z0,z1 in [('FloorLip',.002,.006),('UpperSolidWall',.090,.1025),('ThinRim',.1025,.105)]:
        for i,m in enumerate(band(z0,z1)):visual.append(m);collision.append((f'{group}_{i:02d}',m))
    for i in range(72):
        rib,pieces=curved_rib(i/72);visual.append(rib)
        for j,m in enumerate(pieces):collision.append((f'CurvedRib_{i:02d}_{j}',m))
    for i,m in enumerate(make_handle()):visual.append(m);collision.append((f'SideHandle_{i:02d}',m))
    # Small integral attachment roots, kept on the same long side as the loop.
    for side in [-1,1]:
        m=trimesh.creation.box(extents=[.008,.008,.006]);m.apply_translation([side*.048,-.060,.102]);visual.append(m);collision.append((f'SideHandleRoot_{side+1}',m))
    # Flat moulded logo panel on the front, opposite the handle.
    z0,z1=.052,.080;y0=float(cross_section(z0)[:,1].max());y1=float(cross_section(z1)[:,1].max())
    panel_points=[[x,y,z] for z,y in [(z0,y0),(z1,y1)] for x in [-.023,.023]]
    panel_points=np.array(panel_points+[[x,y-.002,z] for x,y,z in panel_points])
    panel=trimesh.convex.convex_hull(panel_points);visual.append(panel);collision.append(('BrandPanel',panel))
    combined=trimesh.util.concatenate(visual);combined.merge_vertices(digits_vertex=8);combined=trimesh.graph.smooth_shade(combined,angle=math.radians(40));combined.export(D/'meshes/medicine_basket.stl')
    # Quantize before hull generation so STL float32 export cannot open tiny
    # near-coplanar triangles at the tapered rib joints. One micron tolerance.
    collision=[(name,trimesh.convex.convex_hull(np.round(m.vertices,6).astype(np.float32).astype(float))) for name,m in collision]
    temp=D/'.medicine_basket_build.usdc';target=D/'medicine_basket.usdc'
    if temp.exists():temp.unlink()
    stage=Usd.Stage.CreateNew(str(temp));root=UsdGeom.Xform.Define(stage,'/MedicineBasket');stage.SetDefaultPrim(root.GetPrim());UsdGeom.SetStageMetersPerUnit(stage,1);UsdGeom.SetStageUpAxis(stage,'Z')
    UsdPhysics.RigidBodyAPI.Apply(root.GetPrim());UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(.12)
    root.GetPrim().AddAppliedSchema('PhysxRigidBodyAPI');root.GetPrim().CreateAttribute('physxRigidBody:enableCCD',Sdf.ValueTypeNames.Bool).Set(True)
    mat=UsdShade.Material.Define(stage,'/MedicineBasket/Looks/WhitePlastic');shader=UsdShade.Shader.Define(stage,str(mat.GetPath())+'/Surface');shader.CreateIdAttr('UsdPreviewSurface');shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.82,.84,.83));shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.38);mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
    contact=UsdPhysics.MaterialAPI.Apply(mat.GetPrim());contact.CreateStaticFrictionAttr(.8);contact.CreateDynamicFrictionAttr(.65);contact.CreateRestitutionAttr(0.)
    def usdmesh(path,m):
        mesh=UsdGeom.Mesh.Define(stage,path);mesh.CreatePointsAttr(m.vertices.tolist());mesh.CreateFaceVertexCountsAttr([3]*len(m.faces));mesh.CreateFaceVertexIndicesAttr(m.faces.reshape(-1).tolist());mesh.CreateSubdivisionSchemeAttr('none');return mesh
    mesh=usdmesh('/MedicineBasket/Visual',combined);mesh.CreateNormalsAttr(combined.vertex_normals.tolist());mesh.SetNormalsInterpolation('vertex');UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    add_side_label(stage)
    for name,m in collision:
        path='/MedicineBasket/Collisions/'+name;p=usdmesh(path,m);p.CreateVisibilityAttr('invisible');p.CreatePurposeAttr('guide');UsdPhysics.CollisionAPI.Apply(p.GetPrim());UsdPhysics.MeshCollisionAPI.Apply(p.GetPrim()).CreateApproximationAttr('convexHull')
        p.GetPrim().AddAppliedSchema('PhysxCollisionAPI');p.GetPrim().CreateAttribute('physxCollision:contactOffset',Sdf.ValueTypeNames.Float).Set(.0005);p.GetPrim().CreateAttribute('physxCollision:restOffset',Sdf.ValueTypeNames.Float).Set(0.)
        UsdShade.MaterialBindingAPI.Apply(p.GetPrim()).Bind(mat,UsdShade.Tokens.weakerThanDescendants,'physics')
        m.export(D/'meshes'/(name+'.stl'))
    for name,pos in [('HandleGraspFrame',(0,-.0605,.1585)),('LoadFrame',(0,0,.003)),('PlacementFrame',(0,0,0))]:UsdGeom.Xformable(UsdGeom.Xform.Define(stage,'/MedicineBasket/'+name)).AddTranslateOp().Set(Gf.Vec3d(*pos))
    stage.GetRootLayer().customLayerData={'dimensionsM':'0.19 x 0.13 x 0.16','massIsEstimate':True,'handleFixedUpright':True,'sourceReference':'ti lan.mp4','bottomCollision':'Solid 3 mm floor; small drainage holes are visual only'}
    stage.GetRootLayer().Save();os.replace(temp,target)
    urdf=ET.Element('robot',name='medicine_basket');link=ET.SubElement(urdf,'link',name='basket_link');inertial=ET.SubElement(link,'inertial');mp=combined.mass_properties;center=mp['center_mass'];inertia=mp['inertia']*(.12/mp['mass'])
    ET.SubElement(inertial,'origin',xyz=' '.join(map(str,center)),rpy='0 0 0');ET.SubElement(inertial,'mass',value='.12');ET.SubElement(inertial,'inertia',**{k:str(inertia[i,j]) for k,i,j in [('ixx',0,0),('ixy',0,1),('ixz',0,2),('iyy',1,1),('iyz',1,2),('izz',2,2)]})
    v=ET.SubElement(link,'visual');g=ET.SubElement(v,'geometry');ET.SubElement(g,'mesh',filename='meshes/medicine_basket.stl');material=ET.SubElement(v,'material',name='white_plastic');ET.SubElement(material,'color',rgba='0.82 0.84 0.83 1')
    write_label_dae()
    label_visual=ET.SubElement(link,'visual',name='side_print');label_geometry=ET.SubElement(label_visual,'geometry');ET.SubElement(label_geometry,'mesh',filename='meshes/side_label.dae')
    for name,m in collision:
        c=ET.SubElement(link,'collision',name=name);g=ET.SubElement(c,'geometry');ET.SubElement(g,'mesh',filename='meshes/'+name+'.stl')
    ET.indent(urdf);ET.ElementTree(urdf).write(D/'medicine_basket.urdf',encoding='utf-8',xml_declaration=True)
    bounds=combined.bounds;assert np.allclose(bounds[1]-bounds[0],[.19,.13,.16],atol=1e-6),(bounds,bounds[1]-bounds[0])
    manifest={'parameters':PARAM,'bounds_m':bounds.tolist(),'collision_parts':len(collision),'wall_slots':72,'handle_location':'one long side, Y=-0.0605 m','side_label':'side_label.png; approximated visible CECILY PARIS lettering','shape':'near-oval rim, strongly tapered rolled base, rounded curved ribs','reference_frames_s':[0,4.2,5.8,6.8,8.8],'handle_fixed_upright':True,'reference_video':'../../../ti lan.mp4','bottom_holes_visual_only':True,'mass_is_estimate':True,'clear_inner_top_approx_m':[.185,.125],'usable_floor_approx_m':[.149,.089],'single_rigid_body':True,'sha256':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [target,D/'medicine_basket.urdf',D/'meshes/medicine_basket.stl']}}
    current_meshes={'medicine_basket.stl','bottom.stl',*[name+'.stl' for name,_ in collision]}
    for obsolete in (D/'meshes').glob('*.stl'):
        if obsolete.name not in current_meshes:obsolete.unlink()
    (D/'model.json').write_text(json.dumps(manifest,indent=2)+'\n');print('MEDICINE_BASKET_BUILT',json.dumps(manifest),flush=True)
if __name__=='__main__':main()
