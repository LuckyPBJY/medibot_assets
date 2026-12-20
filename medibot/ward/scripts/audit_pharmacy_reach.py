"""Check grasp-height IK for actual stock and both arms of the current URDF.

This is kinematic reach evidence, not collision-free grasp planning/execution.
"""
from pathlib import Path
import json,hashlib,sys
import isaacsim
from pxr import Usd,UsdGeom
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares

R=Path(__file__).resolve().parents[1];O=R/'floor_output'
sys.path.insert(0,str(R.parent/'sim2real/src'))
from medibot_lowlevel.model import Model,ARM_NAMES

def main():
    model=Model();zero=model.fk({});layout=json.loads((O/'layout.json').read_text());stage=Usd.Stage.Open(str(R/'hospital_floor.usdc'));xc=UsdGeom.XformCache();bc=UsdGeom.BBoxCache(0,['default','render'])
    child={j.child:j for j in model.joints.values()};chains={}
    for side in ['left','right']:
        link='openarm_'+side+'_hand';joints=[]
        while link in child:j=child[link];joints.append(j);link=j.parent
        chain=[]
        for j in reversed(joints):
            T=np.eye(4);T[:3,:3]=Rotation.from_euler('xyz',j.rpy).as_matrix();T[:3,3]=j.xyz
            chain.append((j,T,ARM_NAMES[side].index(j.name) if j.name in ARM_NAMES[side] else None))
        chains[side]=chain
    def fk(side,q):
        T=np.eye(4)
        for j,origin,index in chains[side]:
            T=T@origin
            if index is not None:
                motion=np.eye(4);motion[:3,:3]=Rotation.from_rotvec(np.array(j.axis)*q[index]).as_matrix();T=T@motion
        return T
    for s in chains:assert np.max(np.abs(fk(s,np.zeros(7))-zero['openarm_'+s+'_hand']))<1e-9
    solutions={};records=[]
    for item in layout['pharmacy']['stock']:
        prim=stage.GetPrimAtPath(item['path']);position=np.array(xc.GetLocalToWorldTransform(prim).ExtractTranslation());box=bc.ComputeWorldBound(prim).ComputeAlignedBox();top=float(box.GetMax()[2])
        side_y=1 if item['target_bbox_center_m'][1]>0 else -1;base_rot=Rotation.from_euler('z',90*side_y,degrees=True).as_matrix()
        # The hand's fingertip centre is 86.04 mm below its origin in this pose.
        # Grasp high enough to leave the cap at least 6 mm below the palm strap.
        contact_z=max(float(position[2])+.006,top-.065)
        if item['type']=='bottle':
            position=np.array(xc.GetLocalToWorldTransform(stage.GetPrimAtPath(item['path']+'/HeadGraspFrame')).ExtractTranslation());contact_z=float(position[2])
        for arm in ['left','right']:
            hand0=zero['openarm_'+arm+'_hand'];offset=base_rot@hand0[:3,3]
            base=np.array([position[0]-offset[0],side_y*2.32,model.config['physics']['spawn_z']])
            desired=np.array([position[0],position[1],contact_z+.0860388098318])
            target=np.eye(4);target[:3,:3]=hand0[:3,:3];target[:3,3]=base_rot.T@(desired-base)
            key=(arm,*np.round(target[:3,3],5));names=ARM_NAMES[arm]
            if key not in solutions:
                lo=np.array([model.joints[n].lower for n in names]);hi=np.array([model.joints[n].upper for n in names])
                def error(q):
                    T=fk(arm,q);return np.r_[8*(T[:3,3]-target[:3,3]),Rotation.from_matrix(target[:3,:3].T@T[:3,:3]).as_rotvec()]
                sign=1 if arm=='left' else -1
                seeds=[np.array([sign*.8,0,0,.65,0,0,sign*.1]),np.array([sign*1.,0,0,1.,0,0,0]),np.zeros(7)]
                best=None
                for seed in seeds:
                    result=least_squares(error,np.clip(seed,lo+1e-7,hi-1e-7),bounds=(lo,hi),max_nfev=140,gtol=1e-10,ftol=1e-10,xtol=1e-10)
                    if best is None or np.linalg.norm(result.fun)<np.linalg.norm(best.fun):best=result
                    if np.linalg.norm(result.fun)<.003:break
                T=fk(arm,best.x);pe=float(np.linalg.norm(T[:3,3]-target[:3,3]));ae=float(Rotation.from_matrix(target[:3,:3].T@T[:3,:3]).magnitude())
                solutions[key]={'q_rad':best.x.tolist(),'position_error_m':pe,'orientation_error_rad':ae,'passed':bool(pe<.003 and ae<.04)}
            records.append({'object':item['path'],'arm':arm,'base_position_m':base.tolist(),'base_yaw_deg':90*side_y,'contact_height_m':contact_z,'target_hand_position_m':desired.tolist(),**solutions[key]})
    report={'passed':bool(all(r['passed'] for r in records)),'scene_sha256':hashlib.sha256((R/'hospital_floor.usdc').read_bytes()).hexdigest(),'robot_urdf_sha256':hashlib.sha256(model.path.read_bytes()).hexdigest(),
            'object_count':len(layout['pharmacy']['stock']),'arm_target_count':len(records),'distinct_ik_solves':len(solutions),'records':records,
            'scope':'Nominal both-arm grasp-height IK from per-object base positions; not autonomous or collision-checked grasp trajectories.'}
    (O/'reach_validation.json').write_text(json.dumps(report,indent=2)+'\n');print('PHARMACY_REACH',report['passed'],len(records),'arm targets',len(solutions),'distinct IK poses',flush=True)
    assert report['passed'],[r for r in records if not r['passed']][:2]

if __name__=='__main__':main()
