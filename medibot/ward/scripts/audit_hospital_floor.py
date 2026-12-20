"""Inspect actual composed USD geometry, references and authored interaction data."""
from pathlib import Path
import hashlib,json,sys
import isaacsim
from pxr import Usd,UsdGeom,UsdPhysics,UsdShade,UsdUtils,Sdf
import numpy as np,trimesh

R=Path(__file__).resolve().parents[1];O=R/'floor_output';P=R/'hospital_floor.usdc'
def main():
    layout=json.loads((O/'layout.json').read_text());stage=Usd.Stage.Open(str(P));source=Usd.Stage.Open(str(R/'standard_patient_ward.usdc'))
    cache=UsdGeom.BBoxCache(0,['default','render']);checks={};rooms=[]
    def bounds(path):
        box=cache.ComputeWorldBound(stage.GetPrimAtPath(path)).ComputeAlignedBox();return np.array([box.GetMin(),box.GetMax()])
    checks['source_ward_unchanged']=hashlib.sha256((R/'standard_patient_ward.usdc').read_bytes()).hexdigest()==layout['source_ward_sha256']
    checks['four_wards_one_pharmacy']=len(layout['rooms'])==4 and stage.GetPrimAtPath('/World/Pharmacy').IsValid()
    checks['single_physics_scene']=len([p for p in stage.Traverse() if p.IsA(UsdPhysics.Scene)])==1
    required=['HospitalBed_frame','HospitalBed_mattress','HospitalBed_headboard','HospitalBed_side_rail',
              'Patient_trans__organic__asianfemaleskin','Patient_opaque__fabric__scrubsshirt','Draped_lower_body_blanket','Support_pillow',
              'LeftBedsideCabinet_top','RightBedsideCabinet_top','IV_outer_pole','IV_curved_hook','ActiveInfusionBottle','Infusion_line',
              'Monitor_housing','Monitor_cart_tray','Handwash_basin','Soap_dispenser','Waste_bin','VisitorChair_SM_Chair_01a',
              'Visitor_side_table','Nurse_call_handset','Bedhead_service_panel','Reading_light','Parked_privacy_curtain','Window_glass','Bed_number']
    source_xf=UsdGeom.XformCache();dest_xf=UsdGeom.XformCache()
    for item in layout['rooms']:
        path=item['path'];prim=stage.GetPrimAtPath(path)
        present={name:bool(stage.GetPrimAtPath(path+'/'+name) and stage.GetPrimAtPath(path+'/'+name).IsActive()) for name in required}
        intact=[]
        for name in required:
            if name=='ActiveInfusionBottle':continue
            a=source.GetPrimAtPath('/World/'+name);b=stage.GetPrimAtPath(path+'/'+name)
            intact.append(np.array_equal(np.array(UsdGeom.Xformable(a).GetLocalTransformation()),np.array(UsdGeom.Xformable(b).GetLocalTransformation())))
        z={name:float(bounds(path+'/'+name)[1,2]) for name in ['HospitalBed_mattress','Fitted_sheet','LeftBedsideCabinet_top','RightBedsideCabinet_top']}
        iv=max(float(bounds(str(p.GetPath()))[1,2]) for p in prim.GetChildren() if p.GetName().startswith('IV_'))
        forbidden=[p.GetName() for p in prim.GetChildren() if p.IsActive() and p.GetName().startswith(('Rack_','LockableMedicineCabinet','Cabinet_shelf','Cabinet_medicine','Medicine_carton','Oral_bottle','Stored_IV_bottle'))]
        patient_meshes=[]
        for name in [n for n in required if n.startswith('Patient_')]:
            a=source.GetPrimAtPath('/World/'+name);b=stage.GetPrimAtPath(path+'/'+name)
            aa=[np.array(UsdGeom.Mesh(p).GetPointsAttr().Get()) for p in Usd.PrimRange(a) if p.IsA(UsdGeom.Mesh)]
            bb=[np.array(UsdGeom.Mesh(p).GetPointsAttr().Get()) for p in Usd.PrimRange(b) if p.IsA(UsdGeom.Mesh)]
            if 'skin' in name and len(aa)==len(bb):
                source_meshes=[p for p in Usd.PrimRange(a) if p.IsA(UsdGeom.Mesh)]
                unchanged=True
                for original_points,new_points,source_mesh in zip(aa,bb,source_meshes):
                    T=np.array(source_xf.GetLocalToWorldTransform(source_mesh)).T
                    world=original_points@T[:3,:3].T+T[:3,3]
                    body=(world[:,1]<=2.42)|(np.abs(world[:,0]+.8)>=.18)
                    displacement=np.linalg.norm((new_points-original_points)@T[:3,:3].T,axis=1)
                    unchanged=unchanged and np.array_equal(original_points[body],new_points[body]) and displacement.max()<.02
                patient_meshes.append(bool(unchanged))
            else:patient_meshes.append(len(aa)==len(bb) and all(np.array_equal(x,y) for x,y in zip(aa,bb)))
        row={'path':path,'facilities':present,'source_facility_local_transforms_preserved':all(intact),
             'patient_body_arms_hands_preserved_head_only_variation':all(patient_meshes),'heights_m':z,'iv_maximum_m':iv,'medicine_storage_present':forbidden,
             'dynamic_bodies':sum(p.HasAPI(UsdPhysics.RigidBodyAPI) for p in Usd.PrimRange(prim))}
        row['passed']=all(present.values()) and all(intact) and all(patient_meshes) and z['HospitalBed_mattress']<.4 and z['Fitted_sheet']<.4 and max(z['LeftBedsideCabinet_top'],z['RightBedsideCabinet_top'])<=.500001 and iv<=1.000001 and not forbidden and row['dynamic_bodies']==1
        rooms.append(row)
    checks['all_wards_complete_and_dimensions_preserved']=all(r['passed'] for r in rooms)
    from hospital_floor_contact_geometry import ring_hook_gap
    checks['active_iv_ring_no_initial_hook_penetration']=all(ring_hook_gap(stage,r['path'])>=-1e-6 for r in layout['rooms'])
    checks['all_cartons_lying_on_long_face']=all((bounds(i['path'])[1,1]-bounds(i['path'])[0,1])>(bounds(i['path'])[1,2]-bounds(i['path'])[0,2]) for i in layout['pharmacy']['stock'] if i['type']=='carton')
    appearance=[]
    for room in layout['rooms']:
        root=room['path'];skin=stage.GetPrimAtPath(root+'/_materials/trans__organic__asianfemaleskin/Image_Texture').GetAttribute('inputs:scale').Get()
        blanket=stage.GetPrimAtPath(root+'/_materials/Woven_hospital_blanket/Principled_BSDF').GetAttribute('inputs:diffuseColor').Get()
        sleepwear=stage.GetPrimAtPath(root+'/_materials/Patient_pale_blue_sleepwear/Principled_BSDF').GetAttribute('inputs:diffuseColor').Get()
        mesh=next(p for p in Usd.PrimRange(stage.GetPrimAtPath(root+'/Patient_trans__organic__asianfemaleskin')) if p.IsA(UsdGeom.Mesh))
        appearance.append({'room':root,'skin_scale':list(skin),'blanket_rgb':list(blanket),'sleepwear_rgb':list(sleepwear),
                           'skin_mesh_points_sha256':hashlib.sha256(np.array(UsdGeom.Mesh(mesh).GetPointsAttr().Get()).tobytes()).hexdigest()})
    checks['four_distinct_patients_and_bedding']=all(len({tuple(a[key]) if isinstance(a[key],list) else a[key] for a in appearance})==4 for key in ['skin_scale','blanket_rgb','sleepwear_rgb','skin_mesh_points_sha256'])
    cabinets=[]
    for cab in layout['pharmacy']['cabinets']:
        b=bounds(cab['path']);surface=bounds(cab['path']+'/MedicineSurface')
        cabinets.append({'path':cab['path'],'bounds_m':b.tolist(),'top_m':float(b[1,2]),'support_top_m':float(surface[1,2]),
                         'passed':bool(b[1,2]<=1.000001 and abs(surface[1,2]-.5)<1e-6 and b[0,2]>=-1e-6 and np.max(np.abs(b[:,1]))<3.3)})
    checks['all_pharmacy_cabinets_below_1m_and_support_at_50cm']=all(c['passed'] for c in cabinets)
    drugs=[];drug_bounds=[]
    for item in layout['pharmacy']['stock']:
        prim=stage.GetPrimAtPath(item['path']);b=bounds(item['path']);surface=bounds(item['cabinet']+'/MedicineSurface');size=b[1]-b[0]
        supported=b.copy()
        if item['type']=='bottle':
            origin=np.array(UsdGeom.XformCache().GetLocalToWorldTransform(prim).ExtractTranslation());supported[0,1]=origin[1]-.047;supported[1,1]=origin[1]+.047
        valid=prim.HasAPI(UsdPhysics.RigidBodyAPI) and abs(b[0,2]-.5006)<1e-6 and np.all(supported[0,:2]>surface[0,:2]) and np.all(supported[1,:2]<surface[1,:2])
        size_ok=(.02-1e-6<=size[0]<=.03+1e-6) if item['type']=='carton' else (max(size[[0,2]])<=.050001)
        drugs.append({'path':item['path'],'type':item['type'],'dimensions_m':size.tolist(),'bottom_m':float(b[0,2]),'on_own_support':bool(valid),'size_passed':bool(size_ok)})
        drug_bounds.append(b)
    overlaps=[]
    for i,a in enumerate(drug_bounds):
        for j,b in enumerate(drug_bounds[:i]):
            if np.all(np.minimum(a[1],b[1])-np.maximum(a[0],b[0])>1e-6):overlaps.append([i,j])
    checks['all_drugs_dynamic_on_50cm_support']=len(drugs)==layout['medicine_count'] and all(d['on_own_support'] and d['size_passed'] for d in drugs)
    checks['no_medicine_initial_interpenetration']=not overlaps
    infusion_checks=[]
    for item in layout['pharmacy']['stock']:
        if item['type']!='bottle':continue
        prim=stage.GetPrimAtPath(item['path']);parts=list(Usd.PrimRange(prim))
        xf=np.array(UsdGeom.XformCache().GetLocalToWorldTransform(prim)).T
        outward=np.array([0,-np.sign(item['target_bbox_center_m'][1]),0])
        visual=UsdGeom.Mesh(stage.GetPrimAtPath(item['path']+'/IntegralBodyAndRing'))
        mesh=trimesh.Trimesh(vertices=np.array(visual.GetPointsAttr().Get()),faces=np.array(visual.GetFaceVertexIndicesAttr().Get()).reshape(-1,3),process=True)
        infusion_checks.append(bool(sum(p.HasAPI(UsdPhysics.RigidBodyAPI) for p in parts)==1 and
            not any(p.IsA(UsdPhysics.Joint) for p in parts) and
            sum(p.GetName().startswith('RingSegment_') and p.HasAPI(UsdPhysics.CollisionAPI) for p in parts)==32 and
            np.dot(xf[:3,2],outward)>.999 and mesh.is_watertight and mesh.body_count==1 and mesh.euler_number==0))
    checks['all_16_infusion_bottles_integral_open_ring_single_body_head_out']=len(infusion_checks)==16 and all(infusion_checks)

    mixing=[]
    for cab in layout['pharmacy']['cabinets']:
        items=sorted([x for x in layout['pharmacy']['stock'] if x['cabinet']==cab['path']],key=lambda x:bounds(x['path'])[0,0])
        boxes=[bounds(x['path']) for x in items]
        gaps=[float(b[0,0]-a[1,0]) for a,b in zip(boxes,boxes[1:])]
        row=[float(min(abs(b[0,1]),abs(b[1,1]))) for b in boxes]
        front_ok=all(abs(v-(2.7225 if item['type']=='bottle' else 2.7575))<1e-5 for v,item in zip(row,items))
        alternating=all(a['type']!=b['type'] for a,b in zip(items,items[1:]))
        passed=len(items)==8 and alternating and all(abs(g-.15)<1e-5 for g in gaps) and front_ok
        mixing.append({'cabinet':cab['path'],'count':len(items),'types':[x['type'] for x in items],'clear_edge_gaps_m':gaps,'front_row_y_m':row,'passed':bool(passed)})
    checks['all_cabinets_mixed_single_front_row_15cm_clear_gaps']=all(x['passed'] for x in mixing)

    bindings=[]
    for p in stage.Traverse():
        for rel in p.GetRelationships():
            if rel.GetName().startswith('material:binding'):
                targets=rel.GetTargets()
                if not targets or any(not stage.GetPrimAtPath(t.GetPrimPath()) for t in targets):bindings.append(str(p.GetPath())+':'+rel.GetName())
    checks['all_material_bindings_resolve']=not bindings
    layers,assets,unresolved=UsdUtils.ComputeAllDependencies(Sdf.AssetPath(str(P.resolve())))
    checks['all_dependencies_resolve']=not unresolved
    floor=UsdGeom.Mesh(stage.GetPrimAtPath('/World/Structure/Floor'));pts=np.array(floor.GetPointsAttr().Get());indices=list(floor.GetFaceVertexIndicesAttr().Get());faces=[];cursor=0
    for n in floor.GetFaceVertexCountsAttr().Get():
        f=indices[cursor:cursor+n];cursor+=n;faces.extend([[f[0],f[i],f[i+1]] for i in range(1,n-1)])
    mesh=trimesh.Trimesh(vertices=pts,faces=faces,process=True)
    checks['single_floor_is_watertight_solid']=bool(mesh.is_watertight and mesh.is_winding_consistent and mesh.volume>0)
    report={'passed':bool(all(checks.values())),'scene_sha256':hashlib.sha256(P.read_bytes()).hexdigest(),'checks':checks,'rooms':rooms,'appearance_variants':appearance,'pharmacy_cabinets':cabinets,
            'medicines':drugs,'mixed_front_rows':mixing,'medicine_overlaps':overlaps,'invalid_material_bindings':bindings,'unresolved_assets':[str(x) for x in unresolved],
            'floor_mesh':{'watertight':bool(mesh.is_watertight),'winding_consistent':bool(mesh.is_winding_consistent),'volume_m3':float(mesh.volume),'bounds_m':mesh.bounds.tolist()},
            'dependency_layer_count':len(layers),'dependency_asset_count':len(assets)}
    (O/'geometry_audit.json').write_text(json.dumps(report,indent=2)+'\n');print('FLOOR_GEOMETRY_AUDIT',json.dumps(checks),flush=True)
    assert report['passed'],checks

if __name__=='__main__':main()
