"""Record exact object-local geometry and open hook centerlines from the Blender source."""
import bpy,json,math
from pathlib import Path
from mathutils import Vector
R=Path(__file__).resolve().parents[1];dg=bpy.context.evaluated_depsgraph_get();objects={}
for ob in bpy.data.objects:
 if ob.type not in ('MESH','FONT','CURVE'):continue
 ev=ob.evaluated_get(dg);me=ev.to_mesh();vs=[v.co.copy() for v in me.vertices]
 if not vs:ev.to_mesh_clear();continue
 lo=[min(v[i] for v in vs) for i in range(3)];hi=[max(v[i] for v in vs) for i in range(3)];ev.to_mesh_clear()
 item={'type':ob.type,'bounds_local_m':[lo,hi]}
 if ob.type=='MESH':item['primitive_hint']=next((kind for prefix,kind in [('Cube','box'),('Cylinder','cylinder'),('Sphere','ellipsoid')] if ob.data.name.startswith(prefix)),'mesh')
 if ob.type=='FONT':item['text']=ob.data.body
 if ob.type=='CURVE' and ob.data.splines and ob.data.splines[0].type=='BEZIER':
  sp=ob.data.splines[0];pts=sp.bezier_points;path=[]
  def subdivide(a,b,c,d,depth=0):
   chord=d-a;length=chord.length
   error=max(chord.cross(b-a).length,chord.cross(c-a).length)/max(length,1e-12)
   if depth>=14 or (error<=.00035 and length<=.20):
    path.append(list(a));return
   ab=(a+b)/2;bc=(b+c)/2;cd=(c+d)/2;abc=(ab+bc)/2;bcd=(bc+cd)/2;mid=(abc+bcd)/2
   subdivide(a,ab,abc,mid,depth+1);subdivide(mid,bcd,cd,d,depth+1)
  for j in range(len(pts)-1):
   a,b=pts[j],pts[j+1];subdivide(a.co,a.handle_right,b.handle_left,b.co)
  path.append(list(pts[-1].co));item.update({'centerline_local_m':path,'radius_m':ob.data.bevel_depth})
 objects[ob.name.replace('.','_')]=item
(R/'output/collision_blueprint.json').write_text(json.dumps(objects,indent=2));print('COLLISION_BLUEPRINT',len(objects))
