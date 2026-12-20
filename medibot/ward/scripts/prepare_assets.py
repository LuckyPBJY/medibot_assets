"""Copy selected NVIDIA assets already cached on this workstation, with provenance."""
from pathlib import Path
from pxr import Usd, Sdf
import shutil,json
ROOT=Path(__file__).resolve().parents[1]
OLD=Path('/home/fsh/zhaohao/IsaacSim-5.0.0/Medibot')
H=OLD/'Isaac-5.0/Isaac/Environments/Hospital'
D=ROOT/'assets/Hospital'
names=['SM_HospitalBed_02d','SM_BedSideTable_01b','SM_MedShelf_01d','SM_MedicalCabinet_01a','SM_Chair_01a','SM_SupplyCart_01e','SM_Washbasin','SM_SoapDispenser_01a','SM_Toweldispenser_01a','SM_TrashCan_02','SM_FirstAidKit_01a','SM_MedicalBox_01g','SM_PillBottle_01t','SM_WheelChair_01a']
records=[]
for name in names:
 p=H/'Props'/f'{name}.usd'; dest=D/'Props'/p.name;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dest)
 s=Usd.Stage.Open(str(p))
 deps=set()
 for prim in s.Traverse():
  for a in prim.GetAttributes():
   val=a.Get()
   if isinstance(val,Sdf.AssetPath):
    q=(p.parent/val.path).resolve()
    if q.is_file() and q.is_relative_to(H):deps.add(q)
 for q in deps:
  d=D/q.relative_to(H);d.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(q,d)
 records.append({'asset':str(dest.relative_to(ROOT)),'source':'https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.0/Isaac/Environments/Hospital/Props/'+p.name,'cached_source':str(p),'dependencies':[str(q.relative_to(H)) for q in sorted(deps)]})
p=OLD/'patient_room_assets/Isaac/People/Characters/F_Medical_01'
shutil.copytree(p,ROOT/'assets/F_Medical_01',dirs_exist_ok=True)
records.append({'asset':'assets/F_Medical_01/F_Medical_01.usd','source':'https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.0/Isaac/People/Characters/F_Medical_01/F_Medical_01.usd','cached_source':str(p),'notes':'NVIDIA rigged character; reposed and clothing recolored for patient role.'})
(ROOT/'assets/provenance.json').write_text(json.dumps(records,indent=2))
print('Prepared',len(records),'official assets')
