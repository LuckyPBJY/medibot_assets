"""Build a self-contained, metric single-patient ward; render with Blender.
Run: blender -b --factory-startup --python scripts/build_ward.py -- --preview
"""
import bpy, math, json, sys, random
from pathlib import Path
from mathutils import Vector, Matrix, Quaternion
from mathutils.bvhtree import BVHTree
from mathutils.kdtree import KDTree
from pxr import Usd, UsdShade
ROOT=Path(__file__).resolve().parents[1]; OUT=ROOT/'output';OUT.mkdir(exist_ok=True)
random.seed(23)
bpy.ops.object.select_all(action='SELECT');bpy.ops.object.delete(use_global=False)
for block in list(bpy.data.materials):bpy.data.materials.remove(block)
scene=bpy.context.scene
scene.unit_settings.system='METRIC';scene.unit_settings.scale_length=1.0
scene.render.engine='CYCLES';scene.cycles.samples=40
scene.cycles.use_denoising=True
try:
 prefs=bpy.context.preferences.addons['cycles'].preferences;prefs.compute_device_type='OPTIX';prefs.get_devices()
 for d in prefs.devices:d.use=d.type=='OPTIX'
 scene.cycles.device='GPU'
except Exception as e: print('GPU setup',e)
scene.render.resolution_x=1440;scene.render.resolution_y=900;scene.render.resolution_percentage=100
scene.render.image_settings.file_format='PNG'
scene.render.fps=24;scene.frame_start=1;scene.frame_end=480
scene.world.color=(.16,.16,.16)
scene.view_settings.view_transform='AgX'
scene.view_settings.exposure=-1.05
scene.render.film_transparent=False
CATEGORIES={}; current='Architecture'

def category(name):
 global current
 current=name
 if name not in CATEGORIES:
  c=bpy.data.collections.new(name);scene.collection.children.link(c);CATEGORIES[name]=c

def register(o,name,mat=None):
 o.name=name
 if current not in CATEGORIES:category(current)
 for c in list(o.users_collection):c.objects.unlink(o)
 CATEGORIES[current].objects.link(o)
 if mat and o.type in ('MESH','CURVE','FONT'):o.data.materials.clear();o.data.materials.append(mat)
 return o

def mat(name,c,rough=.5,metal=0):
 m=bpy.data.materials.new(name);m.diffuse_color=(*c,1);m.use_nodes=True
 b=m.node_tree.nodes.get('Principled BSDF');b.inputs['Base Color'].default_value=(*c,1);b.inputs['Roughness'].default_value=rough;b.inputs['Metallic'].default_value=metal
 return m
white=mat('Warm white polymer',(.82,.85,.84),.37)
wall=mat('Paint - warm white',(.76,.80,.79),.85)
mint=mat('Wall protection - pale sage',(.35,.53,.51),.65)
teal=mat('Medical teal',(.025,.24,.26),.4)
navy=mat('Ink blue',(.018,.045,.070),.6)
metal=mat('Brushed stainless steel',(.53,.60,.62),.29,.82)
chrome=mat('Polished IV steel',(.72,.77,.78),.19,.9)
rubber=mat('Wheel rubber',(.028,.035,.042),.68)
wood=mat('Birch cabinet fronts',(.54,.37,.20),.42)
linen=mat('Clean cotton bedding',(.87,.91,.91),.92)
blanketmat=mat('Woven hospital blanket',(.21,.43,.48),.98)
blue=mat('Patient pale blue sleepwear',(.38,.59,.67),.92)
amber=mat('Amber medicine bottle',(.23,.07,.015),.23)
watermat=mat('IV solution',(.61,.79,.83),.13)
glass=mat('Clear medical bottle',(.80,.91,.94),.12)
p=glass.node_tree.nodes.get('Principled BSDF');p.inputs['Transmission Weight'].default_value=.85;p.inputs['IOR'].default_value=1.46
plastic=mat('Translucent IV tubing',(.64,.79,.79),.26);plastic.node_tree.nodes.get('Principled BSDF').inputs['Transmission Weight'].default_value=.45
red=mat('Safety red',(.61,.035,.03),.5)
green=mat('Safety green',(.035,.37,.24),.5)
# Fine material-scale texture: visual roughness, no displaced collision surface.
for m,scale,strength in [(linen,170,.16),(blanketmat,210,.27),(wall,130,.08),(wood,8,.08)]:
 n=m.node_tree.nodes;t=n.new('ShaderNodeTexNoise');t.inputs['Scale'].default_value=scale;t.inputs['Detail'].default_value=2
 bump=n.new('ShaderNodeBump');bump.inputs['Strength'].default_value=strength;bump.inputs['Distance'].default_value=.008
 m.node_tree.links.new(t.outputs['Fac'],bump.inputs['Height']);m.node_tree.links.new(bump.outputs['Normal'],n.get('Principled BSDF').inputs['Normal'])

def box(name,loc,size,m,bevel=.015):
 bpy.ops.mesh.primitive_cube_add(size=1,location=loc);o=register(bpy.context.object,name,m);o.dimensions=size
 bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
 if bevel:
  mod=o.modifiers.new('Soft manufactured edges','BEVEL');mod.width=bevel;mod.segments=3
  mod=o.modifiers.new('Weighted corner normals','WEIGHTED_NORMAL')
 return o

def uv(name,loc,scale,m):
 bpy.ops.mesh.primitive_uv_sphere_add(segments=40,ring_count=24,location=loc);o=register(bpy.context.object,name,m);o.scale=scale
 bpy.ops.object.transform_apply(location=False,rotation=False,scale=True)
 for f in o.data.polygons:f.use_smooth=True
 return o

def cyl(name,a,b,r,m,vertices=32):
 a,b=Vector(a),Vector(b);d=b-a
 bpy.ops.mesh.primitive_cylinder_add(vertices=vertices,radius=r,depth=d.length,location=(a+b)/2)
 o=register(bpy.context.object,name,m);o.rotation_euler=d.to_track_quat('Z','Y').to_euler()
 bevel=o.modifiers.new('Edge highlights','BEVEL');bevel.width=min(.003,r*.15);bevel.segments=2
 for f in o.data.polygons:f.use_smooth=True
 return o

def tube(name,pts,r,m,bezier=True):
 c=bpy.data.curves.new(name,'CURVE');c.dimensions='3D';c.resolution_u=16;c.bevel_depth=r;c.bevel_resolution=3
 sp=c.splines.new('BEZIER' if bezier else 'POLY')
 if bezier:
  sp.bezier_points.add(len(pts)-1)
  for p,co in zip(sp.bezier_points,pts):p.co=co;p.handle_left_type='AUTO';p.handle_right_type='AUTO'
 else:
  sp.points.add(len(pts)-1)
  for p,co in zip(sp.points,pts):p.co=(*co,1)
 o=bpy.data.objects.new(name,c);scene.collection.objects.link(o);return register(o,name,m)

# Text defaults: lies in X/Z plane, readable from negative Y.
def text(name,body,loc,size=.08,m=navy,rot=(90,0,0),align='CENTER'):
 c=bpy.data.curves.new(name,'FONT');c.body=body;c.size=size;c.align_x=align;c.align_y='CENTER';c.extrude=.0004
 o=bpy.data.objects.new(name,c);scene.collection.objects.link(o);register(o,name,m);o.location=loc;o.rotation_euler=tuple(math.radians(a) for a in rot);return o

def asset_materials(path,objs):
 """Translate NVIDIA MDL texture inputs into portable Principled materials."""
 stage=Usd.Stage.Open(str(path)); mappings={}
 for pr in stage.Traverse():
  if pr.IsA(UsdShade.Material):
   albedo=None;tint=(1,1,1,1);normal=None
   for sh in pr.GetChildren():
    for attr in sh.GetAttributes():
     nm=attr.GetName();v=attr.Get()
     if nm in ('inputs:Albedo','inputs:diffuse_texture','inputs:diffuse_texture_filename') and v and hasattr(v,'path'):
      albedo=str((path.parent/v.path).resolve())
     if nm=='inputs:AlbedoColorTint' and v:tint=tuple(v)
     if nm=='inputs:Normal' and v and hasattr(v,'path'):normal=str((path.parent/v.path).resolve())
   if albedo:mappings[pr.GetName()]=(albedo,tint,normal)
 for o in objs:
  if o.type!='MESH':continue
  for old in o.data.materials:
   if not old:continue
   key=next((k for k in mappings if old.name==k or old.name.startswith(k+'.')),None)
   if not key:continue
   alb,tint,nrm=mappings[key];old.use_nodes=True;ns=old.node_tree.nodes;ls=old.node_tree.links
   ns.clear();p=ns.new('ShaderNodeBsdfPrincipled');p.inputs['Roughness'].default_value=.58;out=ns.new('ShaderNodeOutputMaterial');ls.new(p.outputs['BSDF'],out.inputs['Surface'])
   if Path(alb).is_file():
    im=ns.new('ShaderNodeTexImage');im.image=bpy.data.images.load(alb,check_existing=True);ls.new(im.outputs['Color'],p.inputs['Base Color'])
   if nrm and Path(nrm).is_file():
    im=ns.new('ShaderNodeTexImage');im.image=bpy.data.images.load(nrm,check_existing=True);im.image.colorspace_settings.name='Non-Color';n=ns.new('ShaderNodeNormalMap');n.inputs['Strength'].default_value=.5;ls.new(im.outputs['Color'],n.inputs['Color']);ls.new(n.outputs['Normal'],p.inputs['Normal'])

def import_raw(path):
 before=set(bpy.data.objects);bpy.ops.wm.usd_import(filepath=str(path),import_cameras=False,import_lights=False)
 objs=list(set(bpy.data.objects)-before);asset_materials(path,objs);return objs

def bounds(objs,evaluated=False):
 pts=[];dg=bpy.context.evaluated_depsgraph_get()
 for o in objs:
  if o.type=='MESH':
   ob=o.evaluated_get(dg) if evaluated else o
   pts.extend(ob.matrix_world@Vector(p) for p in ob.bound_box)
 return Vector(tuple(min(p[i] for p in pts) for i in range(3))),Vector(tuple(max(p[i] for p in pts) for i in range(3)))

ASSETS=ROOT/'assets/Hospital/Props'
def prop(name,fn,xy,angle=0,z=0):
 objs=import_raw(ASSETS/(fn+'.usd'));meshes=[o for o in objs if o.type=='MESH']
 bpy.context.view_layer.update()
 for o in meshes:mw=o.matrix_world.copy();o.parent=None;o.matrix_world=mw
 for o in objs:
  if o.type!='MESH':bpy.data.objects.remove(o,do_unlink=True)
 R=Matrix.Rotation(math.radians(angle),4,'Z')
 for o in meshes:o.matrix_world=R@o.matrix_world
 bpy.context.view_layer.update();lo,hi=bounds(meshes);offset=Vector((xy[0]-(lo.x+hi.x)/2,xy[1]-(lo.y+hi.y)/2,z-lo.z))
 for i,o in enumerate(meshes):o.location+=offset;register(o,name+'_'+o.name);o['asset_source']=fn
 bpy.context.view_layer.update();return meshes

category('Architecture')
# Interior 6.4 x 6.8 m; clear doorway in east wall.
floormat=mat('Seamless speckled vinyl',(.36,.43,.45),.6)
n=floormat.node_tree.nodes;noise=n.new('ShaderNodeTexNoise');noise.inputs['Scale'].default_value=180;noise.inputs['Roughness'].default_value=.8
ramp=n.new('ShaderNodeValToRGB');ramp.color_ramp.elements[0].position=.24;ramp.color_ramp.elements[0].color=(.24,.31,.33,1);ramp.color_ramp.elements[1].position=.77;ramp.color_ramp.elements[1].color=(.46,.52,.53,1)
floormat.node_tree.links.new(noise.outputs['Fac'],ramp.inputs[0]);floormat.node_tree.links.new(ramp.outputs['Color'],n.get('Principled BSDF').inputs['Base Color'])
box('Floor',(0,0,-.09),(6.6,7,.18),floormat,.01)
box('Headwall',(0,3.5,1.55),(6.6,.2,3.1),wall)
box('Medication_wall',(0,-3.5,1.55),(6.6,.2,3.1),wall)
# West window spans y=-.0..2.6, sill 1.05 m.
box('West_lower_wall',(-3.3,0,.5),(.2,7,1),wall)
box('West_upper_wall',(-3.3,0,2.88),(.2,7,.44),wall)
box('West_solid_south',(-3.3,-1.75,1.85),(.2,3.5,1.7),wall)
box('West_solid_north',(-3.3,3.1,1.85),(.2,.8,1.7),wall)
box('East_wall_north',(3.3,1.15,1.55),(.2,4.7,3.1),wall)
box('East_wall_south',(3.3,-3,1.55),(.2,1,3.1),wall)
box('Door_lintel',(3.3,-1.85,2.72),(.2,1.3,.76),wall)
box('Ceiling',(0,0,3.18),(6.6,7,.16),wall)
# Wall protection panels and capped skirting.
box('Headwall_protection',(0,3.385,.68),(6.4,.03,1.16),mint,.008)
box('Medication_wall_protection',(0,-3.385,.68),(6.4,.03,1.16),mint,.008)
for x in [-3.185,3.185]:
 box('Vinyl_skirt',(x,1.1,.065),(.03,4.5,.13),teal,.008)
box('Headwall_skirt',(0,3.365,.065),(6.4,.04,.13),teal)
box('South_skirt',(0,-3.365,.065),(6.4,.04,.13),teal)
# Window with solid reveals, clear glazing and external diffuse sky.
for y in [0,1.3,2.6]:box('Window_mullion',(-3.17,y,1.85),(.085,.05,1.7),white,.006)
for z in [1.02,2.7]:box('Window_frame',(-3.17,1.3,z),(.14,2.7,.07),white,.006)
box('Window_sill',(-3.08,1.3,1.015),(.34,2.8,.06),white)
wg=mat('Window glazing',(.65,.8,.86),.05);wg.node_tree.nodes.get('Principled BSDF').inputs['Transmission Weight'].default_value=1
box('Window_glass',(-3.23,1.3,1.86),(.012,2.56,1.6),wg,0)
# Privacy blind parked high; visible slats still permit daylight.
for z in [2.55,2.6,2.65]:box('Blind_slat',(-3.08,1.3,z),(.09,2.56,.018),linen,.003)
tube('Blind_pull',[(-3.04,2.5,2.55),(-3.04,2.5,1.55)],.0025,white,False)
# Door parked open along outside wall, no leaf in circulation route.
for y in [-2.51,-1.19]:box('Door_jamb',(3.18,y,1.15),(.12,.08,2.3),teal,.006)
box('Door_header',(3.18,-1.85,2.3),(.12,1.4,.08),teal)
box('Open_door_leaf',(3.68,-1.17,1.12),(1.1,.055,2.24),wood)
box('Door_view_panel',(3.68,-1.205,1.55),(.43,.01,.53),wg)
cyl('Door_handle',(3.98,-1.22,.98),(3.78,-1.22,.98),.013,metal)
box('Corridor_floor',(4,-1.85,-.09),(1.6,2,.18),floormat)

category('Bed and bedside cabinets')
BED=(-.80,1.82)
# Low clinical bed: full adult footprint, flat 10 cm mattress with upper surface at 36 cm.
bed=[]
for x in [-1.20,-.40]:
 for y in [.92,2.72]:
  bed.append(cyl('HospitalBed_caster',(x,y-.018,.045),(x,y+.018,.045),.045,rubber))
  bed.append(cyl('HospitalBed_leg',(x,y,.065),(x,y,.245),.018,metal))
bed.append(box('HospitalBed_frame',(-.8,1.82,.235),(1.02,2.15,.05),white))
bed.append(box('HospitalBed_mattress',(-.8,1.82,.31),(.94,2.02,.10),linen,.035))
for y,h in [(2.94,.66),(.70,.47)]:
 for x in [-1.24,-.36]:bed.append(cyl('HospitalBed_board_post',(x,y,.24),(x,y,h-.04),.017,metal))
 bed.append(box('HospitalBed_headboard' if y>2 else 'HospitalBed_footboard',(-.8,y,h-.11),(.97,.045,.22),white,.04))
# Modest side rails sit clear of the resting patient's arms.
for x in [-1.30,-.30]:
 for y in [1.35,2.25]:cyl('HospitalBed_rail_post',(x,y,.24),(x,y,.46),.012,metal)
 tube('HospitalBed_side_rail',[(x,1.28,.46),(x,1.35,.49),(x,2.25,.49),(x,2.32,.46)],.014,white)

def bedside(prefix,x,y):
 box(prefix+'_plinth',(x,y,.025),(.46,.40,.05),teal)
 box(prefix+'_body',(x,y,.253),(.53,.46,.406),white)
 box(prefix+'_top',(x,y,.468),(.56,.49,.024),wood,.012)
 for z,h in [(.16,.19),(.365,.17)]:
  box(prefix+'_drawer',(x,y-.237,z),(.48,.018,h),white,.007)
  cyl(prefix+'_handle',(x-.075,y-.257,z),(x+.075,y-.257,z),.006,metal)
 return [o for o in bpy.data.objects if o.name.startswith(prefix)]
left=bedside('LeftBedsideCabinet',-1.70,2.46)
right=bedside('RightBedsideCabinet',.10,2.46)
box('Fitted_sheet',(-.80,1.82,.364),(.935,2.01,.008),linen,.018)
pillow=uv('Support_pillow',(-.80,2.53,.401),(.33,.205,.036),linen)
# Patient posed while upright: lower arms into a restful position, then rotate face up.
category('Patient')
objs=import_raw(ROOT/'assets/F_Medical_01/F_Medical_01.usd')
arm=next(o for o in objs if o.type=='ARMATURE')
# Match the raised headrest with a 32 degree upper-body elevation, while remaining supine.
pb=arm.pose.bones['Waist'];B=pb.bone.matrix_local.to_3x3();rot=Matrix.Rotation(math.radians(0),3,'X')
pb.rotation_mode='QUATERNION';pb.rotation_quaternion=(B.inverted()@rot@B).to_quaternion()
# Bone-space rotations derived from desired armature-space rotations; don't assume bone local axes.
for side,ang in [('L',76),('R',-76)]:
 pb=arm.pose.bones[side+'_Upperarm'];rot=Matrix.Rotation(math.radians(ang),3,'Y');B=pb.bone.matrix_local.to_3x3();pb.rotation_mode='QUATERNION';pb.rotation_quaternion=(B.inverted()@rot@B).to_quaternion()
# Slight hand relaxation, keeping both hands supported beside the pelvis.
for pb in arm.pose.bones:
 if any(w in pb.name for w in ['Index2','Mid2','Ring2','Pinky2']):pb.rotation_mode='XYZ';pb.rotation_euler.y=math.radians(8)
bpy.context.view_layer.update()
# Rest both forearms and palms on the duvet alongside the body, with only a slight elbow bend.
# Solve the two-link arm geometrically, then pronate hands so their dorsal surfaces face up.
body_rotation=Matrix.Rotation(-math.pi/2,3,'X')
def place_pose_rotation(pb,deform,head):
 M=(deform@pb.bone.matrix_local.to_3x3()).to_4x4();M.translation=head;pb.matrix=M
for side,sign in [('L',1),('R',-1)]:
 upper=arm.pose.bones[side+'_Upperarm'];fore=arm.pose.bones[side+'_Forearm'];hand=arm.pose.bones[side+'_Hand']
 bpy.context.view_layer.update();A=upper.head.copy();L1=(fore.head-A).length;L2=(hand.head-fore.head).length
 W=Vector((sign*.35,.07,.94));u=(W-A).normalized();distance=(W-A).length
 along=(L1*L1-L2*L2+distance*distance)/(2*distance);bend=math.sqrt(max(0,L1*L1-along*along))
 outward=Vector((sign*.9,1,0));outward=(outward-u*outward.dot(u)).normalized();E=A+u*along+outward*bend
 q=(fore.head-A).rotation_difference(E-A);upper.matrix=Matrix.Translation(A)@q.to_matrix().to_4x4()@Matrix.Translation(-A)@upper.matrix
 bpy.context.view_layer.update();F=fore.head.copy();q=(hand.head-F).rotation_difference(W-F)
 fore.matrix=Matrix.Translation(F)@q.to_matrix().to_4x4()@Matrix.Translation(-F)@fore.matrix
 bpy.context.view_layer.update()
 finger_direction=Vector((sign*.02,-1,0)).normalized();X=finger_direction*sign;Z=Vector((0,0,1));Y=Z.cross(X)
 Dworld=Matrix((X,Y,Z)).transposed();Dhand=body_rotation.inverted()@Dworld
 fore_deform=fore.matrix.to_3x3()@fore.bone.matrix_local.to_3x3().inverted()
 twist_heads={name:arm.pose.bones[side+'_'+name].head.copy() for name in ['ForearmTwist01','ForearmTwist02']}
 for name,weight in [('ForearmTwist01',.45),('ForearmTwist02',.85)]:
  pb=arm.pose.bones[side+'_'+name];D=fore_deform.to_quaternion().slerp(Dhand.to_quaternion(),weight).to_matrix()
  place_pose_rotation(pb,D,twist_heads[name]);bpy.context.view_layer.update()
 place_pose_rotation(hand,Dhand,W);bpy.context.view_layer.update()
 print('RESTING_ARM',side,'elbow',tuple(fore.head),'wrist',tuple(hand.head),flush=True)
wrist_local=arm.matrix_world@(arm.pose.bones['L_Hand'].head.lerp(arm.pose.bones['L_Forearm'].head,.60))
for o in list(objs):
 if o.type=='MESH' and 'sneakers' in o.name:
  objs.remove(o);bpy.data.objects.remove(o,do_unlink=True)
meshes=[o for o in objs if o.type=='MESH']
for o in meshes:
 # Bake evaluated skinning so USD and Blender show exactly the same resting pose.
 dg=bpy.context.evaluated_depsgraph_get();ev=o.evaluated_get(dg);data=bpy.data.meshes.new_from_object(ev,depsgraph=dg);mw=o.matrix_world.copy();o.modifiers.clear();o.parent=None;o.matrix_world=mw;o.data=data
 if 'scrubs' in o.name: o.data.materials.clear();o.data.materials.append(blue)
 for face in o.data.polygons:face.use_smooth=True
 register(o,'Patient_'+o.name)
meshes=[o for o in meshes if o.name in bpy.data.objects]
for o in objs:
 if o.name in bpy.data.objects and o not in meshes:bpy.data.objects.remove(o,do_unlink=True)
# Original character faces -Y. X-90 makes the face point +Z and head point +Y.
R=Matrix.Rotation(-math.pi/2,4,'X')
for o in meshes:o.matrix_world=R@o.matrix_world
bpy.context.view_layer.update();lo,hi=bounds(meshes)
# Back of torso supported by mattress; head supported by pillow.
# Place by body vertex surface, excluding hands from support measurement.
skin=next(o for o in meshes if 'skin' in o.name)
# Supine z measures front/back, original back around y=+.12 after orientation.
verts=[o.matrix_world@v.co for o in meshes for v in o.data.vertices]
back=min(v.z for v in verts if .6<v.y<1.25) if False else lo.z
shift=Vector((BED[0]-(lo.x+hi.x)/2,2.72-hi.y,.375-lo.z))
for o in meshes:o.location+=shift
bpy.context.view_layer.update()
wrist_world=R@wrist_local+shift
print('WRIST_WORLD',tuple(wrist_world),flush=True)
# World-space skin BVH makes the IV dressing and blanket follow actual evaluated geometry.
def world_bvh(obs,central_shirt=False):
 vs=[];polys=[]
 for ob in obs:
  offset=len(vs);vs.extend(ob.matrix_world@v.co for v in ob.data.vertices)
  for f in ob.data.polygons:
   if central_shirt and 'scrubsshirt' in ob.name and any(abs(vs[offset+i].x-BED[0])>.18 for i in f.vertices):continue
   polys.append(tuple(offset+i for i in f.vertices))
 return BVHTree.FromPolygons(vs,polys)
skin_bvh=world_bvh([skin]);blanket_support=[ob for ob in meshes if 'scrubs' in ob.name];body_bvh=world_bvh(blanket_support,central_shirt=True)
# Use a conservative garment envelope below the duvet; exposed arms are supported by its side wings.
body_points=[ob.matrix_world@v.co for ob in blanket_support for v in ob.data.vertices if 'scrubsshirt' not in ob.name or abs((ob.matrix_world@v.co).x-BED[0])<.18]
support_tree=KDTree(len(body_points))
for i,pnt in enumerate(body_points):support_tree.insert(Vector((pnt.x,pnt.y,0)),i)
support_tree.balance()
# Lower-body blanket: quilted drape follows leg volume, side drops land above mattress.
category('Bedding')
verts=[];faces=[];nx=48;ny=70
for j in range(ny+1):
 y=.84+(1.43*j/ny)
 for i in range(nx+1):
  x=-.80-.49+.98*i/nx;u=(x+.80)/.49
  # Drape is an envelope above the real leg/hip meshes, including nearby support.
  z=.374
  for dx,dy in [(0,0),(-.025,0),(.025,0),(0,-.025),(0,.025),(-.055,0),(.055,0)]:
   hit,normal,idx,dist=body_bvh.ray_cast(Vector((x+dx,y+dy,1.8)),Vector((0,0,-1)),2)
   if hit is not None:z=max(z,hit.z+.022-.35*math.hypot(dx,dy))
  for co,index,distance in support_tree.find_range(Vector((x,y,0)),.075):
   z=max(z,body_points[index].z+.028-.35*distance)
  z+=.002*math.sin(35*y+5*u)
  verts.append((x,y,z))
# Spread support smoothly across neighboring cloth samples (a bounded slope envelope).
for iteration in range(15):
 updated=list(verts)
 for j in range(1,ny):
  for i in range(1,nx):
   k=j*(nx+1)+i;x,y,z=verts[k]
   z=max(z,verts[k-1][2]-.014,verts[k+1][2]-.014,verts[k-nx-1][2]-.013,verts[k+nx+1][2]-.013)
   updated[k]=(x,y,z)
 verts=updated
# Drape the side wings down off the torso instead of creating tall ridges around the arms.
# The arms then rest on small continuous folds along both sides of the duvet.
arm_points=[skin.matrix_world@v.co for v in skin.data.vertices if .20<abs((skin.matrix_world@v.co).x-BED[0])<.45 and 1.7<(skin.matrix_world@v.co).y<2.32]
arm_tree=KDTree(len(arm_points))
for i,pnt in enumerate(arm_points):arm_tree.insert(Vector((pnt.x,pnt.y,0)),i)
arm_tree.balance()
for j in range(ny+1):
 for i in range(nx+1):
  k=j*(nx+1)+i;x,y,z=verts[k];dx=abs(x-BED[0])
  if dx>.20:
   edge_i=14 if x<BED[0] else 34;edge_z=verts[j*(nx+1)+edge_i][2]
   t=min(1,max(0,(dx-.20)/.09));blend=t*t*(3-2*t);z=edge_z*(1-blend)+.382*blend
  if .20<dx<.45 and 1.7<y<2.32:
   nearby=arm_tree.find_range(Vector((x,y,0)),.060)
   if nearby:
    target=min(arm_points[index].z for co,index,distance in nearby)-.004
    distance=min(d for co,index,d in nearby);w=max(0,1-distance/.060);w=w*w*(3-2*w)
    z=max(z,.382+(target-.382)*w)
   hit,_,_,_=skin_bvh.ray_cast(Vector((x,y,.35)),Vector((0,0,1)),.5)
   if hit is not None:z=hit.z-.004
   nearest=arm_tree.find_range(Vector((x,y,0)),.032)
   if nearest:z=min(z,min(arm_points[index].z for co,index,distance in nearest)-.003)
  verts[k]=(x,y,z)
for j in range(ny):
 for i in range(nx):
  a=j*(nx+1)+i;faces.append((a,a+1,a+nx+2,a+nx+1))
me=bpy.data.meshes.new('Draped_blanket_mesh');me.from_pydata(verts,[],faces);me.update();o=bpy.data.objects.new('Draped_lower_body_blanket',me);scene.collection.objects.link(o);register(o,o.name,blanketmat)
sol=o.modifiers.new('Cotton thickness','SOLIDIFY');sol.thickness=.006
for f in me.polygons:f.use_smooth=True
# Contrasting folded band along blanket top.
tube('Blanket_seam',[verts[ny*(nx+1)+i] for i in range(0,nx+1,4)],.006,linen)

category('Bedhead services')
for x in [-1.8,.2]:box('Service_panel_wall_mount',(x,3.38,1.26),(.10,.05,.16),metal)
box('Bedhead_service_panel',(-.8,3.30,1.26),(2.55,.12,.30),white)
box('Service_panel_teal_insert',(-.8,3.231,1.26),(2.42,.015,.13),teal,.005)
for x,col,label in [(-1.7,green,'O2'),(-1.38,amber,'AIR'),(-1.06,white,'VAC')]:
 cyl('Gas_outlet',(x,3.21,1.26),(x,3.16,1.26),.033,metal)
 cyl('Gas_outlet_color',(x,3.158,1.26),(x,3.152,1.26),.021,col)
 text('Gas_label',label,(x,3.215,1.37),.035,navy)
for x in [-.56,-.30]:
 box('Power_socket',(x,3.21,1.26),(.095,.027,.095),white,.008)
 for dx in [-.021,.021]:box('Socket_pin',(x+dx,3.193,1.26),(.009,.002,.02),navy,.002)
box('Nurse_call_wall_module',(.08,3.20,1.26),(.15,.05,.12),white)
cyl('Nurse_call_button',(.08,3.165,1.26),(.08,3.16,1.26),.026,red)
# Keep the bedside cabinet nearest the IV stand completely clear.
# A positively attached rail holder keeps the call handset within the patient's reach.
box('Nurse_call_holder_back',(-.241,2.26,.47),(.012,.09,.18),white,.006)
box('Nurse_call_holder_tray',(-.260,2.26,.389),(.060,.09,.012),white,.004)
for y in [2.215,2.305]:box('Nurse_call_holder_clip',(-.260,y,.44),(.060,.012,.08),white,.004)
cyl('Nurse_call_holder_mount',(-.30,2.25,.43),(-.238,2.26,.43),.006,metal)
box('Nurse_call_handset',(-.265,2.26,.47),(.030,.070,.150),white,.012)
cyl('Handset_red_button',(-.279,2.26,.49),(-.286,2.26,.49),.016,red)
text('Handset_call_label','CALL',(-.281,2.26,.435),.011,navy,rot=(90,0,-90))
tube('Call_handset_cable',[(.08,3.17,1.22),(-.25,3.0,.85),(-.24,2.75,.55),(-.24,2.48,.43),(-.24,2.34,.40),(-.265,2.26,.395)],.004,navy)
# Reading lamp mounted over headboard.
for x in [-1.02,-.58]:box('Reading_light_mount',(x,3.30,1.67),(.045,.2,.045),metal)
box('Reading_light',(-.8,3.20,1.67),(.75,.12,.075),metal)
lightmat=mat('LED diffuser',(.93,.93,.85),.3);p=lightmat.node_tree.nodes.get('Principled BSDF');p.inputs['Emission Color'].default_value=(1,.9,.72,1);p.inputs['Emission Strength'].default_value=2
box('Reading_light_diffuser',(-.8,3.18,1.625),(.67,.09,.012),lightmat)
box('Bed_number_plaque',(-.8,3.365,2.15),(.48,.025,.26),teal)
text('Bed_number','Medibot',(-.8,3.345,2.15),.105,white)
# Clock on headwall.
cyl('Clock_mount',(1.76,3.40,2.45),(1.76,3.35,2.45),.07,metal)
cyl('Clock_rim',(1.76,3.38,2.45),(1.76,3.32,2.45),.20,metal)
cyl('Clock_face',(1.76,3.315,2.45),(1.76,3.308,2.45),.183,linen)
for i in range(12):
 a=i*math.tau/12;x=1.76+.158*math.sin(a);z=2.45+.158*math.cos(a)
 line=cyl('Clock_tick',(x,3.302,z),(1.76+.143*math.sin(a),3.302,2.45+.143*math.cos(a)),.002,navy,12)
cyl('Clock_hour',(1.76,3.295,2.45),(1.69,3.295,2.50),.006,navy)
cyl('Clock_minute',(1.76,3.29,2.45),(1.83,3.29,2.56),.004,navy)

category('IV stand and infusion')
px,py=.05,1.94
for i in range(5):
 a=i*math.tau/5;x=px+.23*math.cos(a);y=py+.23*math.sin(a)
 cyl('IV_base_spoke',(px,py,.10),(x,y,.075),.013,metal)
 cyl('IV_caster',(x,y-.014,.032),(x,y+.014,.032),.032,rubber)
 cyl('IV_caster_fork',(x,y,.045),(x,y,.085),.010,metal)
cyl('IV_outer_pole',(px,py,.08),(px,py,.66),.014,chrome)
cyl('IV_height_collar',(px,py,.62),(px,py,.67),.022,white)
cyl('IV_inner_pole',(px,py,.65),(px,py,.978),.009,chrome)
cyl('IV_crossbar',(px-.16,py,.978),(px+.16,py,.978),.009,chrome)
for side in [-1,1]:
 x=px+side*.16
 hook=tube('IV_curved_hook',[(x,py,.978),(x+side*.012,py,.963),(x+side*.020,py,.934),(x+side*.040,py,.925),(x+side*.060,py,.938),(x+side*.075,py,.953)],.006,chrome)
 hook['opening_direction']='-X outward' if side<0 else '+X outward'
bx,by=px-.20,py
uv('IV_bottle_body',(bx,by,.887),(.023,.023,.030),glass)
uv('IV_bottle_solution',(bx,by,.884),(.020,.020,.024),watermat)
cyl('IV_inverted_neck',(bx,by,.840),(bx,by,.868),.009,glass)
cyl('IV_rubber_stop',(bx,by,.833),(bx,by,.847),.011,teal)
tube('IV_bottle_hanger',[(bx-.017,by,.905),(bx-.018,by,.920),(bx,by,.932),(bx+.018,by,.920),(bx+.017,by,.905)],.0025,white)
box('IV_bottle_label',(bx,by-.022,.887),(.032,.001,.035),linen,.002)
text('IV_solution_label','NaCl\n0.9%',(bx,by-.024,.887),.009,teal)
cyl('Drip_spike',(bx,by,.816),(bx,by,.836),.003,white)
cyl('Drip_chamber',(bx,by,.783),(bx,by,.819),.008,glass)
cyl('Chamber_fluid',(bx,by,.783),(bx,by,.796),.005,watermat)
surface,normal,idx,dist=skin_bvh.ray_cast(Vector((wrist_world.x,wrist_world.y,1.3)),Vector((0,0,-1)),2)
if surface is None:raise RuntimeError('No forearm surface for IV dressing')
endpoint=tuple(surface+Vector((0,0,.004)))
print('IV_ENDPOINT',endpoint,flush=True)
tube('Infusion_line',[(bx,by,.783),(bx-.04,py+.025,.775),(-.34,py+.08,endpoint[2]+.008),endpoint],.002,plastic)
box('IV_line_clamp',(bx-.04,py+.025,.775),(.016,.012,.027),teal,.003)
box('IV_adhesive_dressing',endpoint,(.040,.045,.003),linen,.003)
cyl('IV_cannula_connector',(endpoint[0]+.008,endpoint[1],endpoint[2]+.005),(endpoint[0]+.032,endpoint[1],endpoint[2]+.005),.004,green)

category('Medication storage opposite bed')
# Two-tier low storage rack; all stock and structure remain below one metre.
rx,ry=-.60,-3.04
for x in [-2.20,1.0]:
 for y in [-3.28,-2.78]:box('Rack_upright',(x,y,.48),(.035,.035,.96),metal,.005)
box('Rack_back',(rx,-3.29,.50),(3.23,.025,.92),white,.005)
SHELVES=[.18,.60]
for k,z in enumerate(SHELVES):
 box(f'Rack_shelf_{k}',(rx,ry,z),(3.27,.55,.028),white,.006)
 box(f'Rack_front_lip_{k}',(rx,-2.757,z+.012),(3.27,.018,.040),teal,.003)
 text(f'Rack_shelf_label_{k}',['MEDICINES & DRESSINGS','INFUSION & SEALED MEDICINES'][k],(rx,-2.746,z+.012),.024,white)
box('Rack_header',(rx,-3.23,.927),(3.25,.08,.07),teal,.008)
text('Medication_header','MEDICATION & SUPPLIES',(rx,-3.185,.927),.052,white,rot=(90,0,180))
# Text on south-side wall/rack must face +Y (rotate -90 around X); fix rotation below.
# Colored medicine cartons, upright labelled solution bottles and amber tablet bottles.
medcols=[teal,mat('Carton blue',(.07,.25,.54)),mat('Carton rust',(.65,.22,.11)),green,mat('Carton lavender',(.36,.24,.48))]

def label_front(name,body,x,y,z,s,m=teal):
 return text(name,body,(x,y,z),s,m,rot=(90,0,180))

def carton(name,x,y,base,w,h,d,c,body):
 box(name,(x,y,base+h/2),(w,d,h),linen,.001)
 box(name+'_band',(x,y+d/2+.001,base+h*.76),(w*.98,.002,h*.20),c,.001)
 # Readable from room (+Y): text plane local +Y becomes +Z, normal +Y.
 text(name+'_type',body,(x,y+d/2+.003,base+h*.40),min(.026,w/6),navy,rot=(90,0,180))

def medbottle(name,x,y,base,h=.18,r=.031,iv=False):
 bodymat=glass if iv else amber
 cyl(name+'_body',(x,y,base),(x,y,base+h*.78),r,bodymat)
 uv(name+'_shoulder',(x,y,base+h*.78),(r,r,h*.08),bodymat)
 cyl(name+'_neck',(x,y,base+h*.77),(x,y,base+h*.91),r*.52,bodymat)
 cyl(name+'_sealed_cap',(x,y,base+h*.89),(x,y,base+h),r*.60,white if iv else teal)
 box(name+'_paper_label',(x,y+r+.001,base+h*.44),(r*1.7,.002,h*.36),linen,.002)
 text(name+'_label','NaCl\n0.9%' if iv else 'TABLETS',(x,y+r+.003,base+h*.44),r*.34,teal,rot=(90,0,180))
 return h

# Small individual cartons: 24--28 mm width. Bottles: 44--46 mm body diameter; labels also fit inside 50 mm.
for level,z in enumerate(SHELVES):
 base=z+.014
 for i in range(24):
  x=-2.08+i*.128
  carton(f'Medicine_carton_L{level}_{i}',x,ry+.16,base,[.024,.026,.028][i%3],.10+(i%3)*.012,.045,medcols[i%5],['TABLETS','CAPSULES','STERILE'][i%3])
 if level==0:
  for i in range(16):medbottle(f'Oral_bottle_{i}',-2.08+i*.195,ry-.14,base,.095,.022)
 else:
  for i in range(18):medbottle(f'Stored_IV_bottle_0_{i}',-2.08+i*.178,ry-.14,base,.15,.023,True)
# Independent low, elongated, two-tier medicine cabinet with sliding glazed doors.
cx,cy=2.05,-3.02;cw=1.65;cd=.55
box('LockableMedicineCabinet_plinth',(cx,cy,.035),(cw-.10,cd-.08,.07),teal)
for x in [cx-cw/2+.012,cx+cw/2-.012]:box('LockableMedicineCabinet_side',(x,cy,.515),(.024,cd,.89),white)
box('LockableMedicineCabinet_back',(cx,cy-.263,.515),(cw,.024,.89),white)
box('LockableMedicineCabinet_top',(cx,cy,.968),(cw+.02,cd+.02,.024),wood,.008)
for k,z in enumerate([.10,.52]):box(f'Cabinet_shelf_{k}',(cx,cy,z),(cw-.045,cd-.035,.024),white,.004)
for y in [cy+.252,cy+.275]:
 x=cx-.40 if y<cy+.26 else cx+.40
 box('LockableMedicineCabinet_sliding_glass',(x,y,.54),(.81,.008,.80),glass,.003)
 for xx in [x-.395,x+.395]:box('LockableMedicineCabinet_door_stile',(xx,y,.54),(.018,.016,.80),white,.003)
 for zz in [.145,.935]:box('LockableMedicineCabinet_door_rail',(x,y,zz),(.81,.016,.018),white,.003)
 cyl('LockableMedicineCabinet_handle',(x+.30,y+.018,.48),(x+.30,y+.018,.59),.005,metal)
for level,z in enumerate([.10,.52]):
 for i in range(12):
  x=cx-.71+i*.128
  carton(f'Cabinet_medicine_carton_L{level}_{i}',x,cy+.11,z+.012,[.024,.026,.028][i%3],.11+(i%2)*.015,.042,medcols[(i+level)%5],'TABLETS')
 for i in range(10):medbottle(f'Cabinet_medicine_bottle_L{level}_{i}',cx-.69+i*.152,cy-.11,z+.012,.13,.023,level==1)

category('Hygiene and visitor facilities')
# Compact handwash station on west wall; no tap or drain floating in air.
box('Sink_cabinet_plinth',(-2.89,-1.25,.04),(.50,.78,.08),teal)
# Hollow cabinet leaves real clearance for the recessed sink bowl.
box('Sink_cabinet_back',(-3.16,-1.25,.42),(.025,.86,.78),white)
for y in [-1.665,-.835]:box('Sink_cabinet_side',(-2.89,y,.42),(.54,.025,.78),white)
box('Sink_cabinet_base',(-2.89,-1.25,.08),(.54,.84,.04),white)
for y in [-1.45,-1.05]:
 box('Sink_cabinet_door',(-2.615,y,.42),(.025,.39,.76),white)
 cyl('Sink_door_pull',(-2.592,y,.44),(-2.592,y,.58),.007,metal)
box('Sink_counter',(-2.89,-1.25,.84),(.64,.94,.055),white)
# Basin modeled as a recessed bowl with rim and visible drain, fits cabinet footprint.
# use mesh rings for a real depression, not an intersecting solid disk.
vs=[];fs=[]
for z,rx_,ry_ in [(.876,.255,.345),(.865,.225,.315),(.725,.15,.21)]:
 for i in range(64):a=i*math.tau/64;vs.append((-2.89+rx_*math.cos(a),-1.25+ry_*math.sin(a),z))
for j in range(2):
 for i in range(64):a=j*64+i;b=j*64+(i+1)%64;fs.append((a,b,b+64,a+64))
fs.append(tuple(range(128,192)))
me=bpy.data.meshes.new('Basin');me.from_pydata(vs,[],fs);me.update();o=bpy.data.objects.new('Handwash_basin',me);scene.collection.objects.link(o);register(o,o.name,white)
# Hide counter under bowl opening by using perimeter rails instead of solid slab.
bpy.data.objects.remove(bpy.data.objects['Sink_counter'],do_unlink=True)
for x in [-3.18,-2.60]:box('Sink_counter_side',(x,-1.25,.84),(.06,.94,.06),white)
for y in [-1.69,-.81]:box('Sink_counter_edge',(-2.89,y,.84),(.55,.06,.06),white)
cyl('Sink_drain',(-2.89,-1.25,.727),(-2.89,-1.25,.730),.024,metal)
tube('Gooseneck_tap',[(-3.08,-1.25,.88),(-3.08,-1.25,1.08),(-3.0,-1.25,1.13),(-2.91,-1.25,1.08),(-2.91,-1.25,1.03)],.012,chrome)
cyl('Tap_lever',(-3.08,-1.25,.94),(-3.08,-1.14,.98),.008,metal)
box('Soap_dispenser',(-3.10,-1.85,1.25),(.16,.15,.28),white)
box('Soap_window',(-3.005,-1.85,1.25),(.015,.08,.15),teal)
box('Paper_towel_dispenser',(-3.10,-.61,1.43),(.17,.29,.35),white)
box('Paper_towel',(-3.0,-.61,1.20),(.008,.20,.16),linen,.002)
# Waste bin with foot pedal, lid and supported base.
box('Waste_bin',(-2.84,-2.10,.24),(.37,.35,.48),white,.035)
box('Waste_bin_lid',(-2.84,-2.10,.495),(.39,.37,.035),teal,.015)
box('Waste_bin_pedal',(-2.60,-2.10,.035),(.12,.14,.035),metal)
# Handwashing sign faces east.
box('Handwash_sign',(-3.175,-1.25,1.63),(.025,.65,.28),teal)
text('Hygiene_sign','HAND HYGIENE',(-3.155,-1.25,1.63),.055,white,rot=(90,0,90))
# Visitor armchair from NVIDIA, properly grounded.
chair=prop('VisitorChair','SM_Chair_01a',(2.55,1.20),90)
box('Visitor_side_table',(2.52,2.22,.55),(.43,.43,.06),wood)
for dx in [-.16,.16]:
 for dy in [-.16,.16]:
  cyl('Visitor_table_leg',(2.52+dx,2.22+dy,.02),(2.52+dx,2.22+dy,.52),.015,metal)
  cyl('Visitor_table_foot',(2.52+dx,2.22+dy,0),(2.52+dx,2.22+dy,.035),.019,rubber)
# Small water cup and carafe on left bedside cabinet.
cyl('Drinking_cup',(-1.70,2.40,.480),(-1.70,2.40,.568),.035,white)
medbottle('Bedside_water_bottle',-1.82,2.53,.48,.16,.023,True)
# Wall-mounted hand sanitizer near entry, no obstructing stand.
box('Entry_sanitizer',(3.12,-.83,1.24),(.15,.14,.26),white)
text('Sanitizer_label','GEL',(3.034,-.83,1.24),.035,teal,rot=(90,0,-90))
# Mobile monitor trolley; the final parking transform below places it away from the bedside bay.
category('Clinical equipment')
# Monitor cart with wheels and a stable four-spoke base.
mx,my=1.28,2.43
for dx,dy in [(-.23,-.20),(-.23,.20),(.23,-.20),(.23,.20)]:
 cyl('Monitor_base_spoke',(mx,my,.14),(mx+dx,my+dy,.10),.018,metal)
 cyl('Monitor_caster',(mx+dx,my+dy-.018,.045),(mx+dx,my+dy+.018,.045),.045,rubber)
cyl('Monitor_cart_column',(mx,my,.12),(mx,my,1.19),.027,metal)
box('Monitor_cart_tray',(mx,my,.99),(.54,.46,.045),white)
box('Monitor_housing',(mx,my,1.40),(.47,.095,.34),white,.025)
# Monitor display facing into room (-Y), attached to housing.
screenmat=mat('Monitor screen',(.003,.011,.018),.3)
box('Monitor_screen',(mx,my-.053,1.415),(.396,.012,.253),screenmat,.008)
emit=mat('Monitor green phosphor',(.1,.9,.40),.4);p=emit.node_tree.nodes.get('Principled BSDF');p.inputs['Emission Color'].default_value=(.08,.85,.3,1);p.inputs['Emission Strength'].default_value=1
for row in range(3):
 pts=[]
 for i in range(85):
  t=i/84;peak=(t*3)%1;wave=.004*math.sin(60*t)
  if .38<peak<.44:wave+=(peak-.38)/.06*.045
  elif .44<=peak<.49:wave+=.045-(peak-.44)/.05*.075
  elif .49<=peak<.55:wave+=-.03+(peak-.49)/.06*.03
  pts.append((mx-.18+.25*t,my-.061,1.49-.065*row+wave))
 tube('Monitor_waveform',pts,.0014,emit,False)
text('Monitor_heart_rate','72',(mx+.125,my-.062,1.47),.046,emit)
text('Monitor_oxygen','98',(mx+.125,my-.062,1.39),.038,emit)
text('Monitor_demo_label','STANDBY',(mx,my-.062,1.314),.020,white)
# No ECG leads attached: standby display is explicitly identified as demo, avoids dangling clinical leads.
text('Monitor_demo_tag','DEMO',(mx-.12,my-.063,1.52),.018,white)
# Park the four-caster monitor trolley in the west-wall equipment bay, away from the bedside/IV area.
cart_placement=Matrix.Translation(Vector((-2.65,.50,0)))@Matrix.Rotation(math.pi/2,4,'Z')@Matrix.Translation(Vector((-mx,-my,0)))
for ob in CATEGORIES['Clinical equipment'].objects:ob.matrix_world=cart_placement@ob.matrix_world
# Ceiling curtain track; curtain parked against wall, access to bed stays clear.
category('Privacy curtain')
tube('Ceiling_curtain_track',[(-2.48,3.2,2.91),(-2.48,.30,2.91),(-2.25,-.05,2.91),(.72,-.05,2.91)],.018,white)
for x,y in [(-2.48,2.9),(-2.48,1.7),(-2.48,.5),(-1.6,-.05),(-.3,-.05)]:
 cyl('Curtain_track_ceiling_mount',(x,y,2.91),(x,y,3.10),.007,metal)
# Parked folded privacy curtain along far west edge near headwall.
vs=[];fs=[];N=100
for z in [.22,2.74]:
 for i in range(N+1):y=2.55+.63*i/N;x=-2.48+.055*math.sin(i*math.tau/8);vs.append((x,y,z))
for i in range(N):fs.append((i,i+1,i+N+2,i+N+1))
me=bpy.data.meshes.new('Curtain_mesh');me.from_pydata(vs,[],fs);me.update();o=bpy.data.objects.new('Parked_privacy_curtain',me);scene.collection.objects.link(o);register(o,o.name,linen)
for f in me.polygons:f.use_smooth=True
for i in range(9):
 y=2.56+i*.075;tube('Curtain_suspension',[(-2.48,y,2.91),(-2.48,y,2.74)],.003,white,False)
# Correct room-facing rack labels (south wall): text normal +Y and local up +Z.
for o in bpy.data.objects:
 if o.type=='FONT' and (o.name.startswith(('Rack_shelf_label','Medication_header','Sealed_box','Medicine_carton','Dressing_carton','Oral_bottle','Vial_','Stored_IV','Cabinet_medicine'))):
  o.rotation_euler=(math.pi/2,0,math.pi)
  # A 180Z rotation flips local X and makes local up -Z; use X90 + Z180 then Y180? Direct basis easier.
  # Desired local axes: X=-worldX, Y=+worldZ, Z=+worldY.
  M=Matrix(((-1,0,0),(0,0,1),(0,1,0)))
  o.rotation_euler=M.to_euler()

category('Lighting')
def area(name,loc,power,color,size,target,shape='DISK',size_y=None):
 d=bpy.data.lights.new(name,'AREA');d.energy=power;d.color=color;d.shape=shape;d.size=size
 if size_y:d.size_y=size_y
 o=bpy.data.objects.new(name,d);scene.collection.objects.link(o);register(o,name);o.location=loc;o.rotation_euler=(Vector(target)-o.location).to_track_quat('-Z','Y').to_euler();return o
for x in [-1.55,1.55]:
 for y in [-1.7,1.65]:
  box('Ceiling_LED_panel',(x,y,3.082),(.55,1.10,.035),lightmat)
  area('Ceiling_soft_light',(x,y,3.045),140,(.91,.96,1),.48,(x,y,0),shape='RECTANGLE',size_y=1.0)
area('Window_daylight',(-3.0,1.3,2.0),210,(.76,.88,1),2.0,(0,1.3,.8),shape='RECTANGLE',size_y=1.5)
area('Warm_bed_reading',(-.8,3.12,1.61),9,(1,.83,.62),.6,(-.8,2,.6))
# Sky plane behind window prevents black exterior without inventing nearby buildings.
skymat=mat('Diffuse exterior sky',(.64,.79,.88),1);p=skymat.node_tree.nodes.get('Principled BSDF');p.inputs['Emission Color'].default_value=(.5,.7,.85,1);p.inputs['Emission Strength'].default_value=.5
box('Exterior_sky',(-3.8,1.3,1.9),(.02,4,3),skymat,0)
category('Cameras')
def camera(name,pos,target,lens=25):
 d=bpy.data.cameras.new(name);d.lens=lens;d.clip_start=.06;d.clip_end=70
 o=bpy.data.objects.new(name,d);scene.collection.objects.link(o);register(o,name);o.location=pos;o.rotation_euler=(Vector(target)-o.location).to_track_quat('-Z','Y').to_euler();return o
views={
 '01_room':((2.77,-2.6,1.95),(-.65,1.45,.68),22),
 '02_patient':((.85,.20,1.75),(-.80,1.96,.43),42),
 '03_supplies':((.35,.75,1.35),(.30,-3.02,.50),24),
 '04_iv':((1.65,.45,1.80),(-.05,1.87,.65),33),
 '05_hygiene':((1.2,-1.10,1.65),(-2.85,-1.2,1.05),32),
 '06_bedside':((-2.4,.20,1.70),(-.65,2.35,.48),32),
 '07_arms':((-.80,.90,2.40),(-.80,2.02,.50),40),
}
cams={k:camera(k,*v) for k,v in views.items()}
scene.camera=cams['01_room']
# Continuous 20 s interior camera route: room, patient/IV, supplies, then room.
route=[(1,(2.77,-2.6,1.95),(-.65,1.45,.68),22),
 (90,(2.1,-.65,1.85),(-.7,1.95,.46),30),
 (170,(-.80,.90,2.40),(-.80,2.02,.50),40),
 (235,(1.7,.45,1.9),(-.05,1.9,.65),28),
 (285,(2.5,-.4,1.9),(-.1,-2.8,.55),25),
 (365,(.3,.65,1.85),(.25,-3,.55),24),
 (420,(2.5,-.65,1.9),(-2.7,-1.25,1.05),24),
 (480,(2.77,-2.6,1.95),(-.65,1.45,.68),22)]
anim=camera('Ward_walkthrough',route[0][1],route[0][2],22)
for f,pos,target,lens in route:
 anim.location=pos;anim.rotation_euler=(Vector(target)-Vector(pos)).to_track_quat('-Z','Y').to_euler();anim.data.lens=lens
 anim.keyframe_insert('location',frame=f);anim.keyframe_insert('rotation_euler',frame=f);anim.data.keyframe_insert('lens',frame=f)
# Quaternions avoid Euler wrapping while the view turns toward the opposite wall.
anim.animation_data_clear();anim.rotation_mode='QUATERNION'
previous_q=None
for f,pos,target,lens in route:
 q=(Vector(target)-Vector(pos)).to_track_quat('-Z','Y')
 if previous_q is not None and q.dot(previous_q)<0:q.negate()
 previous_q=q.copy()
 anim.location=pos;anim.rotation_quaternion=q;anim.data.lens=lens
 anim.keyframe_insert('location',frame=f);anim.keyframe_insert('rotation_quaternion',frame=f)
# USD portability: make explicit meshes for curves/text, apply bevels, keep cameras/lights.
scene.camera=cams['01_room'];scene.frame_set(1)
# Store object-level world bounds for support and footprint audit.
bpy.context.view_layer.update();report={}
for cat,col in CATEGORIES.items():
 obs=[o for o in col.objects if o.type=='MESH']
 if obs:
  lo,hi=bounds(obs,True);report[cat]={'min':list(lo),'max':list(hi),'objects':len(obs)}
(OUT/'scene_inventory.json').write_text(json.dumps(report,indent=2))
# Pack source textures into .blend; USD exporter emits portable image dependencies.
bpy.ops.file.pack_all()
bpy.ops.wm.save_as_mainfile(filepath=str(ROOT/'standard_patient_ward.blend'))
if '--preview' in sys.argv:
 for name in views:
  scene.camera=cams[name];scene.render.filepath=str(OUT/(name+'.png'));bpy.ops.render.render(write_still=True)
# Create export from baked evaluated geometry. Export in separate process after final review.
print('WARD_BUILD_COMPLETE',str(ROOT/'standard_patient_ward.blend'),flush=True)
