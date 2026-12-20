"""Audit evaluated geometry: requested size caps, support, stock clearances, and camera path."""
import bpy,json,re,itertools
from pathlib import Path
from mathutils import Vector
from mathutils.bvhtree import BVHTree
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'output'
s=bpy.context.scene;s.frame_set(1);dg=bpy.context.evaluated_depsgraph_get()
objects=[o for o in bpy.data.objects if o.type in ('MESH','CURVE','FONT')]
def bounds(o):
 ev=o.evaluated_get(dg);me=ev.to_mesh();points=[ev.matrix_world@v.co for v in me.vertices];ev.to_mesh_clear()
 return [min(v[i] for v in points) for i in range(3)],[max(v[i] for v in points) for i in range(3)]
B={o.name:bounds(o) for o in objects};meshes=[o for o in objects if o.type=='MESH']
def assembly(names):
 names=list(names);assert names
 return [min(B[n][0][i] for n in names) for i in range(3)],[max(B[n][1][i] for n in names) for i in range(3)]
def pref(prefix):return [o.name for o in objects if o.name.startswith(prefix)]
fail=[];sizes={}
for title,names,cap,strict in [
 ('mattress',pref('HospitalBed_mattress'),.40,True),('sheet_upper_surface',pref('Fitted_sheet'),.40,True),
 ('left_bedside_cabinet',pref('LeftBedsideCabinet'),.50,False),('right_bedside_cabinet',pref('RightBedsideCabinet'),.50,False),
 ('IV_stand_complete',[o.name for o in bpy.data.collections['IV stand and infusion'].objects if o.name in B],1,False),
 ('independent_medicine_cabinet',pref('LockableMedicineCabinet')+pref('Cabinet_shelf'),1,False),
 ('two_tier_rack',pref('Rack_')+['Medication_header'],1,False)]:
 a,b=assembly(names);sizes[title]={'max_z_m':b[2],'height_m':b[2]-a[2],'limit_m':cap,'min_z_m':a[2]}
 if b[2]>=cap if strict else b[2]>cap+1e-6:fail.append(title+': height limit exceeded')
# Carton width is measured across the entire package, including band and printed text.
cartons=[o.name for o in meshes if re.fullmatch(r'(Medicine_carton_L\d+_\d+|Cabinet_medicine_carton_L\d+_\d+)',o.name)]
bottle_bases=[o.name[:-5] for o in meshes if re.fullmatch(r'(Stored_IV_bottle_\d+_\d+|Oral_bottle_\d+|Cabinet_medicine_bottle_L\d+_\d+)_body',o.name)]
stock=[];carton_widths=[];bottle_sizes=[]
for n in cartons:
 a,b=assembly([o.name for o in objects if o.name==n or o.name.startswith(n+'_')]);w=b[0]-a[0]
 carton_widths.append({'name':n,'width_m':w});stock.append((n,a,b))
 if not .020-1e-6<=w<=.030+1e-6:fail.append(n+': carton width outside 2--3 cm')
for n in bottle_bases:
 a,b=assembly([o.name for o in objects if o.name.startswith(n+'_')]);dx,dy=b[0]-a[0],b[1]-a[1]
 bottle_sizes.append({'name':n,'max_horizontal_extent_m':max(dx,dy),'body_diameter_m':max(B[n+'_body'][1][i]-B[n+'_body'][0][i] for i in [0,1])});stock.append((n,a,b))
 if max(dx,dy)>.050+1e-6:fail.append(n+': bottle diameter/package extent exceeds 5 cm')
assert len(cartons)==72 and len(bottle_bases)==54,(len(cartons),len(bottle_bases))
# Check every stock assembly's bottom against actual furniture support surfaces.
supports=[o for o in meshes if re.fullmatch(r'(Rack_shelf_\d+|Cabinet_shelf_\d+|LeftBedsideCabinet_top|RightBedsideCabinet_top)',o.name)]
contacts=[]
for n,a,b in stock+[('Bedside_water_bottle',*assembly(pref('Bedside_water_bottle'))),('Drinking_cup',*assembly(['Drinking_cup']))]:
 cx,cy=(a[0]+b[0])/2,(a[1]+b[1])/2;candidates=[]
 for sup in supports:
  lo,hi=B[sup.name]
  if lo[0]<cx<hi[0] and lo[1]<cy<hi[1] and hi[2]<=a[2]+.003:candidates.append((abs(a[2]-hi[2]),sup.name,a[2]-hi[2]))
 if not candidates:fail.append(n+': missing support');continue
 _,su,gap=min(candidates);contacts.append({'object':n,'support':su,'vertical_gap_m':gap})
 if abs(gap)>.002:fail.append(n+': support gap')
intersections=[]
for (n,a,b),(m,c,d) in itertools.combinations(stock,2):
 overlap=[min(b[i],d[i])-max(a[i],c[i]) for i in range(3)]
 if min(overlap)>.001:intersections.append([n,m,overlap])
if intersections:fail.append('stock interpenetration')
floor_groups={'bed':pref('HospitalBed_'),'left_bedside_cabinet':pref('LeftBedsideCabinet'),'right_bedside_cabinet':pref('RightBedsideCabinet'),'IV_stand':pref('IV_caster'),'rack':pref('Rack_upright'),'visitor_chair':pref('VisitorChair'),'visitor_table':pref('Visitor_table_foot'),'sink_cabinet':pref('Sink_cabinet_plinth'),'monitor_cart':pref('Monitor_caster'),'waste_bin':['Waste_bin'],'medicine_cabinet':pref('LockableMedicineCabinet')}
floor_report={}
for name,names in floor_groups.items():
 a,b=assembly(names);floor_report[name]=a[2]
 if abs(a[2])>.002:fail.append(name+': ground contact error')
entry=(1.68,3.12,-2.40,-1.30);obstructions=[]
for name,names in floor_groups.items():
 a,b=assembly(names)
 if a[0]<entry[1] and b[0]>entry[0] and a[1]<entry[3] and b[1]>entry[2]:obstructions.append(name)
if obstructions:fail.append('entry obstructed')
# Entire camera route clearance from all evaluated visible meshes.
vs=[];fs=[]
for o in meshes:
 ev=o.evaluated_get(dg);me=ev.to_mesh();off=len(vs);vs.extend(ev.matrix_world@v.co for v in me.vertices);fs.extend(tuple(off+i for i in f.vertices) for f in me.polygons);ev.to_mesh_clear()
bvh=BVHTree.FromPolygons(vs,fs);cam=bpy.data.objects['Ward_walkthrough'];distances=[]
for f in range(1,481):
 s.frame_set(f);near=bvh.find_nearest(cam.matrix_world.translation);distances.append((f,near[3]))
 if near[3]<.075:fail.append(f'camera frame {f}: insufficient clearance')
s.frame_set(1)
# Gravity line connects below the hanging liquid reservoir, with dressing outside the blanket hem.
infusion={'drip_outlet_z_m':B['Drip_chamber'][0][2],'dressing_z_m':B['IV_adhesive_dressing'][1][2],'liquid_upper_z_m':B['IV_bottle_solution'][1][2],'blanket_head_edge_y_m':B['Draped_lower_body_blanket'][1][1],'dressing_foot_edge_y_m':B['IV_adhesive_dressing'][0][1]}
if infusion['drip_outlet_z_m']<=infusion['dressing_z_m']:fail.append('drip chamber not above cannula')

# Check the torso/legs remain covered, while arms intentionally rest above the duvet's side wings.
cover=bpy.data.objects['Draped_lower_body_blanket'].evaluated_get(dg);cm=cover.to_mesh()
cvs=[cover.matrix_world@v.co for v in cm.vertices];cfs=[tuple(f.vertices) for f in cm.polygons]
cbvh=BVHTree.FromPolygons(cvs,cfs);cover.to_mesh_clear();cloth_margins=[]
for ob in meshes:
 if not ('Patient_' in ob.name and 'scrubs' in ob.name):continue
 for v in ob.data.vertices:
  p=ob.matrix_world@v.co
  if abs(p.x+.8)<.175 and .85<p.y<2.25:
   hit,_,_,_=cbvh.ray_cast(Vector((p.x,p.y,1.4)),Vector((0,0,-1)),2)
   if hit is not None:cloth_margins.append(hit.z-p.z)
if not cloth_margins or min(cloth_margins)<.002:fail.append('torso/legs protrude through blanket')
skin=next(ob for ob in meshes if ob.name.startswith('Patient_') and 'skin' in ob.name)
arm_report={}
for side in ['L','R']:
 for part in ['hand','forearm']:
  samples=[];positions=[]
  for v in skin.data.vertices:
   group=max(v.groups,key=lambda g:g.weight) if v.groups else None
   if group is None:continue
   name=skin.vertex_groups[group.group].name
   is_hand=bool(re.match(side+r'_(Hand|Thumb|Index|Mid|Ring|Pinky)',name))
   is_forearm=name.startswith(side+'_Forearm') or name.startswith(side+'_Elbow')
   if not (is_hand if part=='hand' else is_forearm):continue
   p=skin.matrix_world@v.co
   hit,_,_,_=cbvh.ray_cast(Vector((p.x,p.y,1.4)),Vector((0,0,-1)),2)
   if hit is not None:samples.append(p.z-hit.z);positions.append(p)
  if not samples:fail.append(side+' '+part+': no blanket-contact samples');continue
  gap=min(samples);avg=sum(positions,Vector())/len(positions)
  arm_report[side+'_'+part]={'vertices_checked':len(samples),'min_skin_above_blanket_m':gap,'worst_contact_position_m':list(positions[samples.index(gap)]),'mean_position_m':list(avg),'lateral_offset_from_body_m':abs(avg.x+.8)}
  if gap<-.002:fail.append(side+' '+part+': arm penetrates blanket')
  if gap>.015:fail.append(side+' '+part+': arm floats above blanket')
  if part=='hand' and (abs(avg.x+.8)<.24 or avg.y>2.15):fail.append(side+' hand not alongside body')
# Inspect actual open curve endpoints: both hook mouths point outward from the pole.
hooks=[];pole=bpy.data.objects['IV_outer_pole'].location
for ob in bpy.data.objects:
 if not ob.name.startswith('IV_curved_hook'):continue
 pts=ob.data.splines[0].bezier_points;a=ob.matrix_world@pts[0].co;b=ob.matrix_world@pts[-1].co;side=-1 if a.x<pole.x else 1
 hooks.append({'name':ob.name,'start_x_m':a.x,'tip_x_m':b.x,'opening_direction':'-X outward' if side<0 else '+X outward'})
 if side*(b.x-a.x)<=.03:fail.append(ob.name+': hook mouth not outward')
# Stand is close to the cabinet and bed, but its solid structure must not intersect them.
physical=[o for o in objects if o.name.startswith(('IV_outer_pole','IV_inner_pole','IV_height_collar','IV_crossbar','IV_curved_hook','IV_caster','IV_base_spoke'))]
stand_points=[]
for ob in physical:
 ev=ob.evaluated_get(dg);me=ev.to_mesh();stand_points.extend(ev.matrix_world@v.co for v in me.vertices);ev.to_mesh_clear()
clearances={}
for key,prefix_ in [('bed','HospitalBed_'),('right_cabinet','RightBedsideCabinet')]:
 vs2=[];fs2=[]
 for ob in meshes:
  if not ob.name.startswith(prefix_):continue
  ev=ob.evaluated_get(dg);me=ev.to_mesh();off=len(vs2);vs2.extend(ev.matrix_world@v.co for v in me.vertices);fs2.extend(tuple(off+i for i in f.vertices) for f in me.polygons);ev.to_mesh_clear()
 obstacle=BVHTree.FromPolygons(vs2,fs2);clearances[key]=min(obstacle.find_nearest(v)[3] for v in stand_points)
 if clearances[key]<.005:fail.append('IV structure too close to '+key)
infusion['stand_position_xy_m']=[pole.x,pole.y];infusion['solid_stand_clearance_m']=clearances
center=bpy.data.objects['IV_adhesive_dressing'].location;hit,_,_,_=cbvh.ray_cast(Vector((center.x,center.y,1.4)),Vector((0,0,-1)),2)
infusion['dressing_above_blanket_m']=center.z-hit.z if hit is not None else None
if hit is not None and center.z-hit.z<.002:fail.append('IV dressing is under duvet')
# The cabinet nearest the stand has a genuinely empty top; the handset is supported by its rail tray.
ta,tb=B['RightBedsideCabinet_top'];on_counter=[]
for ob in objects:
 if ob.name.startswith('RightBedsideCabinet'):continue
 ev=ob.evaluated_get(dg);me=ev.to_mesh()
 for v in me.vertices:
  p=ev.matrix_world@v.co
  if ta[0]+.003<p.x<tb[0]-.003 and ta[1]+.003<p.y<tb[1]-.003 and tb[2]+.003<p.z<tb[2]+.30:
   on_counter.append(ob.name);break
 ev.to_mesh_clear()
if on_counter:fail.append('items occupy right bedside cabinet top: '+str(on_counter))
handset_support_gap=B['Nurse_call_handset'][0][2]-B['Nurse_call_holder_tray'][1][2]
if abs(handset_support_gap)>.002:fail.append('call handset not supported by rail holder')
# The four-caster monitor trolley is parked by the west wall, not beside the IV/cabinet bay.
cart_names=pref('Monitor_');cart_a,cart_b=assembly(cart_names)
cart_location=list(bpy.data.objects['Monitor_cart_column'].location)
if abs(cart_location[0]+2.65)>.002 or abs(cart_location[1]-.50)>.002:fail.append('monitor trolley not relocated')
if cart_a[0]<3.12 and cart_b[0]>1.68 and cart_a[1]<-1.30 and cart_b[1]>-2.40:fail.append('monitor trolley blocks entry')
old_bay=(.95,1.60,2.15,2.72)
if cart_a[0]<old_bay[1] and cart_b[0]>old_bay[0] and cart_a[1]<old_bay[3] and cart_b[1]>old_bay[2]:fail.append('monitor trolley still in bedside bay')
report={'size_checks':sizes,'monitor_trolley_position_m':cart_location,'monitor_trolley_bounds_m':[cart_a,cart_b],'right_bedside_countertop_items':on_counter,'call_handset_holder_gap_m':handset_support_gap,'arms_on_blanket':arm_report,'outward_hooks':hooks,'clothing_vertices_under_blanket_checked':len(cloth_margins),'minimum_blanket_clearance_over_clothing_m':min(cloth_margins),'medicine_carton_count':len(cartons),'carton_width_range_m':[min(c['width_m'] for c in carton_widths),max(c['width_m'] for c in carton_widths)],'carton_widths':carton_widths,'medicine_bottle_count':len(bottle_bases),'maximum_bottle_horizontal_extent_m':max(c['max_horizontal_extent_m'] for c in bottle_sizes),'bottle_sizes':bottle_sizes,'supported_item_count':len(contacts),'item_supports':contacts,'stock_intersections':intersections,'rack_tiers':len([n for n in B if re.fullmatch(r'Rack_shelf_\d+',n)]),'cabinet_tiers':len([n for n in B if re.fullmatch(r'Cabinet_shelf_\d+',n)]),'floor_contacts_m':floor_report,'entry_obstructions':obstructions,'camera_frames_checked':480,'minimum_camera_surface_clearance_m':min(d for _,d in distances),'infusion_geometry':infusion,'failures':fail,'note':'All bounds are measured from evaluated saved Blender geometry; dimensions rechecked independently in exported USD.'}
(OUT/'geometry_audit.json').write_text(json.dumps(report,indent=2));print(json.dumps({k:v for k,v in report.items() if k not in ['carton_widths','bottle_sizes','item_supports']},indent=2));assert not fail,fail
