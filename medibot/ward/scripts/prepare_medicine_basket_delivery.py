"""Keep video reference frames beside the reconstruction and verify delivery."""
from pathlib import Path
import hashlib,json,xml.etree.ElementTree as ET
import numpy as np,trimesh,imageio.v2 as imageio
from PIL import Image,ImageDraw,ImageFont,ImageOps
R=Path(__file__).resolve().parents[2];D=R/'assets/medicine_basket';O=R/'analysis/medicine_basket';VIDEO=R.parent/'ti lan.mp4'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()

def main():
    ref=O/'reference';ref.mkdir(exist_ok=True);reader=imageio.get_reader(VIDEO)
    frames={}
    for t in [0,4.2,5.8,6.8,8.8]:
        im=Image.fromarray(reader.get_data(round(t*30)));im.save(ref/f'frame_{t:04.1f}s.png');frames[t]=im
    reader.close()
    font='/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc';title=ImageFont.truetype(font,29);small=ImageFont.truetype(font,21)
    sheet=Image.new('RGB',(1440,2110),(244,246,245));draw=ImageDraw.Draw(sheet)
    draw.text((32,15),'视频原篮体与重建模型对照',font=title,fill=(25,65,65))
    draw.text((32,59),'外形 19 × 13 × 16 cm · 篮身 10.5 cm · 侧置提手高 5.5 cm、宽 10 cm',font=small,fill=(35,65,65))
    rows=[(0,(115,55,500,550),'preview.png',(300,175,990,750),'侧置提手、椭圆篮口与收底'),(4.2,(0,20,470,560),'top_view.png',(300,100,1010,750),'篮内空间与底部孔阵'),(6.8,(0,60,540,690),'side_view.png',(290,60,1000,760),'弯曲竖条、底缘和侧面字样')]
    for j,(t,box,name,mbox,note) in enumerate(rows):
        y=110+j*660;draw.text((25,y),f'视频 {t:.1f} 秒',font=small,fill=(30,65,65));draw.text((745,y),'重建模型 · '+note,font=small,fill=(30,65,65))
        left=ImageOps.contain(frames[t].crop(box),(680,600),Image.Resampling.LANCZOS);right=ImageOps.contain(Image.open(O/name).crop(mbox),(680,600),Image.Resampling.LANCZOS)
        sheet.paste(left,(20+(680-left.width)//2,y+40+(600-left.height)//2));sheet.paste(right,(740+(680-right.width)//2,y+40+(600-right.height)//2))
    sheet.save(O/'reference_comparison.png')
    tree=ET.parse(D/'medicine_basket.urdf');meshrefs=tree.findall('.//mesh');assert all((D/m.get('filename')).is_file() for m in meshrefs)
    assert len(tree.findall('.//link'))==1
    collisions=tree.findall('.//collision/geometry/mesh')
    for m in collisions:assert trimesh.load(D/m.get('filename'),force='mesh').is_volume,m.attrib
    ns={'c':'http://www.collada.org/2005/11/COLLADASchema'};dae=ET.parse(D/'meshes/side_label.dae')
    for im in dae.findall('.//c:image/c:init_from',ns):assert (D/'meshes'/im.text).is_file()
    model=json.loads((D/'model.json').read_text());result=json.loads((O/'validation.json').read_text());assert result['passed']
    assert result['basket_asset_sha256']==sha(D/'medicine_basket.usdc')
    for f,h in model['sha256'].items():assert h==sha(D/f if f!='medicine_basket.stl' else D/'meshes'/f)
    reader=imageio.get_reader(O/'loading_test.mp4');n=0
    for frame in reader:assert frame.shape==(800,1280,3);n+=1
    reader.close();assert n==60
    handles=trimesh.util.concatenate([trimesh.load(p,force='mesh') for p in (D/'meshes').glob('SideHandle_*.stl')]);assert np.allclose(handles.bounds[:,1],[-.065,-.056],atol=1e-6);assert np.allclose(handles.bounds[:,0],[-.05,.05],atol=1e-6);assert abs(handles.bounds[1,2]-.16)<1e-6
    paths=[D/'medicine_basket.usdc',D/'medicine_basket.urdf',D/'side_label.png',D/'model.json',D/'README.txt',*sorted((D/'meshes').glob('*'))]
    report={'passed':True,'reference_video_sha256':sha(VIDEO),'reference_frames_s':list(frames),'relative_mesh_references_checked':len(meshrefs),'convex_collision_volumes_checked':len(collisions),'side_handle_position_and_width_checked':True,'video_frames_decoded':n,'review_sha256':{p.name:sha(p) for p in [O/'validation.json',O/'loading_test.mp4',O/'reference_comparison.png']},'sha256':{str(p.relative_to(D)):sha(p) for p in paths},'source_scripts_sha256':{p:sha(R/'ward/scripts'/p) for p in ['build_medicine_basket.py','validate_medicine_basket.py','prepare_medicine_basket_delivery.py']}}
    (O/'delivery.json').write_text(json.dumps(report,indent=2)+'\n');print('VIDEO_REFERENCE_BASKET_DELIVERY_VERIFIED',len(collisions),'collision pieces',n,'video frames',flush=True)
if __name__=='__main__':main()
