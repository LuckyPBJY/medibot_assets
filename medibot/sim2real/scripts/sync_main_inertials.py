"""Restore real-main arm inertials and finger limits without rescaling geometry."""
from pathlib import Path
import hashlib,json,re,sys,xml.etree.ElementTree as ET
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from medibot_lowlevel.model import Model,SIM2REAL

def main():
    model=Model();ref=SIM2REAL/'reference/main';text=model.path.read_text();before=hashlib.sha256(text.encode()).hexdigest()
    arm=yaml.safe_load((ref/'arm_inertials.yaml').read_text());hand=yaml.safe_load((ref/'hand_inertials.yaml').read_text())
    changes=[]
    for side in ['left','right']:
        entries={**{f'openarm_{side}_{name}':(data,-1 if side=='left' else 1) for name,data in arm.items()},
            **{f'openarm_{side}_{name}':(data,1) for name,data in hand.items()}}
        for name,(data,reflect) in entries.items():
            link=model.root.find(f"link[@name='{name}']");assert link is not None,name
            original=link.find('inertial');assert original is not None,name
            node=ET.Element('inertial');origin=data['origin']
            ET.SubElement(node,'origin',xyz=' '.join(str(float(origin[k])*(reflect if k=='y' else 1)) for k in ['x','y','z']),
                rpy=' '.join(str(float(origin[k])) for k in ['roll','pitch','yaw']))
            ET.SubElement(node,'mass',value=str(data['mass']))
            ET.SubElement(node,'inertia',**{'i'+k:str(v) for k,v in data['inertia'].items()})
            ET.indent(node,space='  ',level=2)
            replacement=ET.tostring(node,encoding='unicode').strip()
            pattern=r'(<link\s+name="'+re.escape(name)+r'"[^>]*>)(.*?)(</link>)'
            def replace(match):
                body,count=re.subn(r'<inertial>.*?</inertial>',lambda _:replacement,match.group(2),count=1,flags=re.S)
                assert count==1,name
                return match.group(1)+body+match.group(3)
            text,count=re.subn(pattern,replace,text,count=1,flags=re.S);assert count==1,name
            changes.append({'link':name,'old_mass_kg':float(original.find('mass').get('value')),'main_mass_kg':data['mass']})
    for name in [f'openarm_{side}_finger_joint{i}' for side in ['left','right'] for i in [1,2]]:
        pattern=r'(<joint\s+name="'+re.escape(name)+r'"[^>]*>)(.*?)(</joint>)'
        def replace_limit(match):
            body,count=re.subn(r'<limit\b[^>]*/>',lambda _:'<limit effort="333" lower="0" upper="0.044" velocity="10" />',match.group(2),count=1)
            assert count==1,name
            return match.group(1)+body+match.group(3)
        text,count=re.subn(pattern,replace_limit,text,count=1,flags=re.S);assert count==1,name
    after=ET.fromstring(text)
    # Prove that measured installation geometry, axes and all collision/visual
    # assets remain exactly the same XML subtrees.
    for tag in ['link','joint']:
        old={n.get('name'):n for n in model.root.findall(tag)};new={n.get('name'):n for n in after.findall(tag)}
        assert set(old)==set(new)
        for name,a in old.items():
            b=new[name]
            for item in list(a):
                if item.tag=='inertial' or (tag=='joint' and 'finger_joint' in name and item.tag=='limit'):a.remove(item)
            for item in list(b):
                if item.tag=='inertial' or (tag=='joint' and 'finger_joint' in name and item.tag=='limit'):b.remove(item)
            assert ET.tostring(a)==ET.tostring(b),(tag,name)
    model.path.write_text(text)
    report={'reference_main_commit':model.config['reference_main_commit'],'before_urdf_sha256':before,
        'after_urdf_sha256':hashlib.sha256(model.path.read_bytes()).hexdigest(),'restored_links':changes,
        'finger_limits':{'lower_m':0.,'upper_m':.044,'velocity_m_s':10.,'effort_N':333.},
        'geometry_axes_visuals_and_collisions_unchanged':True}
    (SIM2REAL/'generated/main_inertial_alignment.json').write_text(json.dumps(report,indent=2)+'\n');print('MAIN_INERTIALS_SYNCHRONIZED',len(changes))

if __name__=='__main__':main()
