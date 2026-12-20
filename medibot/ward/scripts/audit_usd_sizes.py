"""Independent size audit of final exported USD mesh vertices, in stage/world metres."""
from pxr import Usd,UsdGeom
from pathlib import Path
import numpy as np,json,re
R=Path(__file__).resolve().parents[1];s=Usd.Stage.Open(str(R/'standard_patient_ward.usdc'));xc=UsdGeom.XformCache();groups={};point_groups={}
for p in s.Traverse():
 if not p.IsA(UsdGeom.Mesh):continue
 a=np.array(UsdGeom.Mesh(p).GetPointsAttr().Get(),dtype=float)
 if not len(a):continue
 a=(np.c_[a,np.ones(len(a))]@np.array(xc.GetLocalToWorldTransform(p)))[:,:3]
 name=str(p.GetPath()).split('/')[2];point_groups.setdefault(name,[]).append(a);lo=a.min(0);hi=a.max(0)
 if name in groups:lo=np.minimum(lo,groups[name][0]);hi=np.maximum(hi,groups[name][1])
 groups[name]=(lo,hi)
def union(names):
 names=list(names);assert names
 return np.min([groups[n][0] for n in names],axis=0),np.max([groups[n][1] for n in names],axis=0)
def prefix(t):return [n for n in groups if n.startswith(t)]
checks={};fail=[]
for key,names,cap in [('mattress',prefix('HospitalBed_mattress'),.4),('sheet',prefix('Fitted_sheet'),.4),('left_bedside',prefix('LeftBedsideCabinet'),.5),('right_bedside',prefix('RightBedsideCabinet'),.5),('IV_stand',prefix('IV_')+prefix('Infusion_')+prefix('Drip_')+prefix('Chamber_fluid'),1),('medicine_cabinet',prefix('LockableMedicineCabinet')+prefix('Cabinet_shelf'),1),('medicine_rack',prefix('Rack_')+prefix('Medication_header'),1)]:
 a,b=union(names);checks[key]={'top_z_m':float(b[2]),'min_z_m':float(a[2]),'cap_m':cap}
 if b[2]>=cap if cap==.4 else b[2]>cap+1e-6:fail.append(key+': exceeded height')
cartons=[n for n in groups if re.fullmatch(r'(Medicine_carton_L\d+_\d+|Cabinet_medicine_carton_L\d+_\d+)',n)]
bottles=[n[:-5] for n in groups if re.fullmatch(r'(Oral_bottle_\d+|Stored_IV_bottle_\d+_\d+|Cabinet_medicine_bottle_L\d+_\d+)_body',n)]
widths=[];diams=[]
for n in cartons:
 a,b=union(k for k in groups if k==n or k.startswith(n+'_'));w=float(b[0]-a[0]);widths.append(w)
 if not .020-1e-6<=w<=.030+1e-6:fail.append(n+': wrong carton width')
for n in bottles:
 a,b=union(k for k in groups if k.startswith(n+'_'));d=float(max((b-a)[:2]));diams.append(d)
 if d>.050+1e-6:fail.append(n+': wrong bottle diameter')
assert len(cartons)==72 and len(bottles)==54
ta,tb=groups['RightBedsideCabinet_top'];on_counter=[]
for n,arrays in point_groups.items():
 if n.startswith('RightBedsideCabinet'):continue
 a=np.concatenate(arrays);inside=(a[:,0]>ta[0]+.003)&(a[:,0]<tb[0]-.003)&(a[:,1]>ta[1]+.003)&(a[:,1]<tb[1]-.003)&(a[:,2]>tb[2]+.003)&(a[:,2]<tb[2]+.30)
 if inside.any():on_counter.append(n)
if on_counter:fail.append('right bedside countertop is not empty')
cart_a,cart_b=union(prefix('Monitor_'))
if not (-3.1<cart_a[0]<cart_b[0]<-2.3 and .1<cart_a[1]<cart_b[1]<.9):fail.append('monitor trolley not in west equipment bay')
report={'monitor_trolley_bounds_m':[cart_a.tolist(),cart_b.tolist()],'right_bedside_countertop_items':on_counter,'stage_meters_per_unit':UsdGeom.GetStageMetersPerUnit(s),'source':'actual USD mesh points transformed to world space','height_checks':checks,'carton_count':len(cartons),'carton_width_range_m':[min(widths),max(widths)],'medicine_bottle_count':len(bottles),'max_bottle_package_horizontal_extent_m':max(diams),'rack_tiers':len([n for n in groups if re.fullmatch(r'Rack_shelf_\d+',n)]),'cabinet_tiers':len([n for n in groups if re.fullmatch(r'Cabinet_shelf_\d+',n)]),'failures':fail}
(R/'output/usd_size_audit.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2));assert not fail,fail
