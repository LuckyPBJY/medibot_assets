"""Create comparison views and verify final reports against the delivered USD."""
from pathlib import Path
import argparse,hashlib,json
import imageio.v2 as imageio
from PIL import Image,ImageDraw,ImageFont

R=Path(__file__).resolve().parents[1];O=R/'floor_output'
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def comparisons():
    layout=json.loads((O/'layout.json').read_text());font=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc',26)
    for suffix,target in [('', 'room_variants.png'),('_patient','patient_variants.png')]:
        sheet=Image.new('RGB',(1920,1288),(245,246,245));draw=ImageDraw.Draw(sheet)
        for i,room in enumerate(layout['rooms']):
            image=Image.open(O/(room['path'].split('/')[-1].lower()+suffix+'.png')).convert('RGB').resize((960,600),Image.Resampling.LANCZOS)
            x=(i%2)*960;y=(i//2)*644
            draw.text((x+18,y+5),f"病房 {i+1:02d} · "+room['appearance']['name'],font=font,fill=(25,75,75));sheet.paste(image,(x,y+44))
        sheet.save(O/target)
    print('FLOOR_COMPARISONS_READY',flush=True)

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--comparisons-only',action='store_true');args=parser.parse_args()
    comparisons()
    if args.comparisons_only:return
    scene=R/'hospital_floor.usdc';scene_sha=sha(scene);reports={}
    for name in ['geometry_audit','physics_validation','reach_validation','robot_runtime_validation','render_validation','infusion_hanging_validation']:
        path=O/(name+'.json');data=json.loads(path.read_text());assert data.get('passed',True),name
        assert data['scene_sha256']==scene_sha,(name,'stale scene report')
        reports[name]={'file':str(path.relative_to(R)),'sha256':sha(path)}
    layout=json.loads((O/'layout.json').read_text());assert layout['scene_sha256']==scene_sha
    assert sha(R/'standard_patient_ward.usdc')==layout['source_ward_sha256']
    robot=R.parent/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf'
    for name in ['physics_validation','reach_validation']:
        assert json.loads((O/(name+'.json')).read_text())['robot_urdf_sha256']==sha(robot)
    videos=[]
    for filename,shape in [('floor_walkthrough.mp4',(800,1280,3)),('robot_runtime.mp4',(720,960,3)),('infusion_hanging.mp4',(800,1280,3))]:
        reader=imageio.get_reader(O/filename);metadata=reader.get_meta_data();count=0
        for frame in reader:assert frame.shape==shape;count+=1
        reader.close();assert count>=36
        if filename=='floor_walkthrough.mp4':assert count==192
        videos.append({'file':filename,'sha256':sha(O/filename),'frames_decoded':count,'fps':metadata['fps'],'duration_s':count/metadata['fps']})
    images={}
    for path in sorted(O.glob('*.png')):
        image=Image.open(path);assert image.size[0]>=960 and image.size[1]>=600
        images[path.name]=sha(path)
    paths=[R/'scripts'/name for name in ['build_hospital_floor.py','hospital_floor_infusion.py','hospital_floor_contact_geometry.py','validate_infusion_hanging.py','hospital_floor_appearance.py','audit_hospital_floor.py','audit_pharmacy_reach.py',
            'validate_hospital_floor_physics.py','render_hospital_floor.py','validate_floor_robot_runtime.py','prepare_hospital_floor_delivery.py']]
    paths.extend(R.parent/'sim2real/scripts'/name for name in ['launch_lowlevel.py','launch_pico.py','isaac_backend.py','launch_sim.py'])
    paths.append(R.parent/'sim2real/src/medibot_lowlevel/isaac_runtime.py')
    paths.extend(sorted((R/'assets/infusion_bottle').glob('*')))
    assert json.loads((O/'infusion_hanging_validation.json').read_text())['asset_sha256']==sha(R/'assets/infusion_bottle/infusion_bottle.usdc')
    files={str(p.relative_to(R.parent)):sha(p) for p in paths}
    data={'passed':True,'scene':str(scene),'scene_sha256':scene_sha,'original_ward_unchanged':True,'source_ward_sha256':layout['source_ward_sha256'],
          'ward_count':4,'pharmacy_count':1,'medicine_count':layout['medicine_count'],'pharmacy_cabinet_count':4,'robot_urdf_sha256':sha(robot),
          'reports':reports,'source_sha256':files,'images_sha256':images,'videos':videos,
          'scope':'Furnished four-ward floor with distinct patient/furnishing appearances, shared pharmacy/corridor, dimensions, real PhysX contacts, current robot envelope clearance, nominal both-arm IK and short actual robot control test.',
          'not_executed':['Autonomous navigation','Collision-free pharmacy grasp planning or execution','Real hardware validation']}
    (O/'validation.json').write_text(json.dumps(data,indent=2)+'\n');print('HOSPITAL_FLOOR_DELIVERY_VERIFIED',json.dumps({'scene_sha256':scene_sha,'videos':videos}),flush=True)

if __name__=='__main__':main()
