"""Match visual materials to the user's real robot video; preserve all physics.

Run with the Isaac Python environment (numpy, scipy and trimesh). No web assets
or runtime material overrides are required after the local assets are authored.
"""
from pathlib import Path
import copy, hashlib, json, re, xml.etree.ElementTree as ET
import numpy as np
import trimesh
from scipy.spatial import cKDTree

R=Path(__file__).resolve().parents[1]
P=R/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf'
O=R/'analysis/materials/video_color_match'
COLORS={'plastic_white':(.90,.89,.86),'motor_black':(.014,.015,.017),
        'deck_black':(.018,.020,.022),'rubber_black':(.010,.011,.012),
        'chassis_silver_white':(.78,.79,.78),'aluminium':(.60,.62,.64),
        'machined_aluminium':(.36,.39,.42)}
NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}

def signature(node):
    return node.tag,dict(node.attrib),[signature(c) for c in node]

def colored_obj(source,destination,labels,mesh=None):
    if mesh is None:mesh=trimesh.load(source,force='mesh',process=False)
    assert len(labels)==len(mesh.faces)
    lines=['# Same triangles as '+source.name,'mtllib '+destination.with_suffix('.mtl').name]
    lines+=['v '+' '.join(format(float(x),'.17g') for x in v) for v in mesh.vertices]
    last=None
    for face,kind in zip(mesh.faces,labels):
        if kind!=last:lines.append('usemtl '+kind);last=kind
        lines.append('f '+' '.join(str(int(i)+1) for i in face))
    destination.write_text('\n'.join(lines)+'\n')
    materials=[]
    for kind in sorted(set(labels)):
        metal=kind in ['aluminium','machined_aluminium'];rgb=COLORS[kind]
        materials+=['newmtl '+kind,'Ka 0.15 0.15 0.15','Kd '+' '.join(map(str,rgb)),
                    'Ks '+('0.55 0.55 0.55' if metal else '0.04 0.04 0.04'),
                    'Ns '+('100' if metal else '18'),'Pm '+('1' if metal else '0'),'Pr '+('.28' if metal else '.65'),'d 1','']
    destination.with_suffix('.mtl').write_text('\n'.join(materials))
    check=trimesh.load(destination,force='mesh',process=False)
    # Materials may reorder vertices/faces, so compare the full triangle multiset.
    def triangles(m):
        a=np.round(m.triangles,8);a=np.sort(a,axis=1).reshape(-1,9)
        return a[np.lexsort(a.T[::-1])]
    assert np.array_equal(triangles(mesh),triangles(check)),destination
    return {'source':str(source.relative_to(R)),'result':str(destination.relative_to(R)),
            'triangles':len(mesh.faces),'geometry_unchanged':True,
            'material_triangles':{k:sum(x==k for x in labels) for k in sorted(set(labels))}}

def edit_mtl(path,assignment):
    chunks=re.split(r'(?=^newmtl )',path.read_text(),flags=re.M);out=[]
    for chunk in chunks:
        if not chunk.startswith('newmtl '):out.append(chunk);continue
        name=chunk.splitlines()[0].split()[1];kind=assignment[name];rgb=COLORS[kind]
        chunk=re.sub(r'^Kd .*$', 'Kd '+' '.join(map(str,rgb)),chunk,flags=re.M)
        chunk=re.sub(r'^Ks .*$', 'Ks '+('0.55 0.55 0.55' if kind=='aluminium' else '0.04 0.04 0.04'),chunk,flags=re.M)
        chunk=re.sub(r'^Ns .*$', 'Ns '+('100' if kind=='aluminium' else '18'),chunk,flags=re.M)
        out.append(chunk.rstrip()+'\n\n')
    path.write_text(''.join(out))

def color_d435i():
    """Author silver on the camera mesh, since importers may ignore URDF colors."""
    path=R/'assets/realsense/meshes/d435.dae';tree=ET.parse(path)
    geometry=ET.tostring(tree.find('c:library_geometries',NS))
    for effect in tree.findall('c:library_effects/c:effect',NS):
        technique=effect.find('c:profile_COMMON/c:technique',NS)
        shader=next(iter(technique));shader.tag='{'+NS['c']+'}phong'
        shader.find('c:diffuse/c:color',NS).text=' '.join(map(str,[*COLORS['aluminium'],1]))
        for name,value in [('specular','0.55 0.55 0.55 1'),('shininess','100')]:
            node=shader.find('c:'+name,NS)
            if node is None:node=ET.SubElement(shader,'{'+NS['c']+'}'+name)
            tag='color' if name=='specular' else 'float';child=node.find('c:'+tag,NS)
            if child is None:child=ET.SubElement(node,'{'+NS['c']+'}'+tag)
            child.text=value
    assert geometry==ET.tostring(tree.find('c:library_geometries',NS))
    ET.register_namespace('',NS['c']);tree.write(path,encoding='utf-8',xml_declaration=True)

def color_gripper_fingers():
    """White printed fingers, silver slide blocks, black inner contact faces."""
    source=R/'assets/openarm_description/meshes/ee/openarm_hand/visual/finger.dae'
    tree=ET.parse(source);triangles=[];labels=[]
    for mesh in tree.findall('c:library_geometries/c:geometry/c:mesh',NS):
        arrays={n.get('id'):np.fromstring(n.find('c:float_array',NS).text,sep=' ').reshape(-1,3) for n in mesh.findall('c:source',NS)}
        vertices={n.get('id'):n.find("c:input[@semantic='POSITION']",NS).get('source')[1:] for n in mesh.findall('c:vertices',NS)}
        for tri in mesh.findall('c:triangles',NS):
            inputs=tri.findall('c:input',NS);stride=max(int(n.get('offset','0')) for n in inputs)+1
            inp=next(n for n in inputs if n.get('semantic')=='VERTEX')
            idx=np.fromstring(tri.find('c:p',NS).text,sep=' ',dtype=int).reshape(-1,stride)[:,int(inp.get('offset','0'))]
            points=arrays[vertices[inp.get('source')[1:]]][idx].reshape(-1,3,3)
            triangles.extend(points)
            if 'mat_0_009' in tri.get('material'):labels.extend(['aluminium']*len(points))
            else:
                centres=points.mean(1)
                # Native CAD millimetres: inner tip surface, matching the existing
                # contact-pad region. Recolor existing faces; add no geometry.
                pad=(np.abs(centres[:,0])<9)&(centres[:,1]<46.5)&(centres[:,2]>735)
                labels.extend(np.where(pad,'rubber_black','plastic_white').tolist())
    mesh=trimesh.Trimesh(vertices=np.array(triangles).reshape(-1,3),faces=np.arange(len(triangles)*3).reshape(-1,3),process=False)
    assert 'rubber_black' in labels
    destination=R/'assets/openarm_d405_wrist_mount/derived/finger_video_color.obj'
    return colored_obj(source,destination,labels,mesh=mesh)

def color_shoulder_covers():
    """Separate the two plastic end covers from the actual shoulder motor band."""
    source=R/'assets/openarm_description/meshes/arm/v10/visual/link0.obj'
    scene=trimesh.load(source,force='scene',process=False);meshes=[];labels=[]
    cover_bounds=[]
    for name,mesh in scene.geometry.items():
        kinds=np.full(len(mesh.faces),'plastic_white',dtype=object)
        if name=='material_0':
            kinds[:]='motor_black'
            merged=mesh.copy();merged.merge_vertices(merge_tex=True,merge_norm=True)
            covers=[]
            for part in merged.split(only_watertight=False):
                # Exact CAD components: inner cover z=.8..12 mm and outer
                # cover z=52.8..62.5 mm; motor body z=16.5..49.8 stays black.
                if part.area>8000 and (part.bounds[1,2]<=12.001 or part.bounds[0,2]>=52.799):
                    covers.append(part);cover_bounds.append(part.bounds.tolist())
            assert len(covers)==2,cover_bounds
            distances,_=cKDTree(np.vstack([p.triangles_center for p in covers])).query(mesh.triangles_center)
            kinds[distances<1e-7]='plastic_white'
        meshes.append(mesh);labels.extend(kinds.tolist())
    assert len(cover_bounds)==2
    destination=R/'assets/openarm_description/meshes/arm/v10/visual/link0_video_color.obj'
    result=colored_obj(source,destination,labels,mesh=trimesh.util.concatenate(meshes))
    result['white_shoulder_cover_bounds_mm']=cover_bounds
    result['motor_band_remains_black']=True
    return result

def color_shoulder_outer_shell():
    """White covers of the second shoulder axis, with internal motor kept black."""
    source=R/'assets/openarm_description/meshes/arm/v10/visual/link1.dae'
    tree=ET.parse(source);triangles=[];labels=[];partitions=[]
    for mesh in tree.findall('c:library_geometries/c:geometry/c:mesh',NS):
        arrays={n.get('id'):np.fromstring(n.find('c:float_array',NS).text,sep=' ').reshape(-1,3) for n in mesh.findall('c:source',NS)}
        vertices={n.get('id'):n.find("c:input[@semantic='POSITION']",NS).get('source')[1:] for n in mesh.findall('c:vertices',NS)}
        for tri in mesh.findall('c:triangles',NS):
            inputs=tri.findall('c:input',NS);stride=max(int(n.get('offset','0')) for n in inputs)+1
            inp=next(n for n in inputs if n.get('semantic')=='VERTEX')
            idx=np.fromstring(tri.find('c:p',NS).text,sep=' ',dtype=int).reshape(-1,stride)[:,int(inp.get('offset','0'))]
            points=arrays[vertices[inp.get('source')[1:]]][idx].reshape(-1,3,3)
            bounds=np.array([points.reshape(-1,3).min(0),points.reshape(-1,3).max(0)])
            # The 98 mm wide motor assembly has plastic axial covers and a
            # ribbed black case sharing one source CAD material.
            motor='mat_1_001' in tri.get('material')
            kinds=np.full(len(points),'motor_black' if motor else 'plastic_white',dtype=object)
            if motor and np.ptp(bounds[:,1])>90:
                # Keep the ribbed cylindrical motor case black. Only its axial
                # end-cover faces and 2 mm rim are white, as in the real video.
                centres=points.mean(1)
                end_cover=(centres[:,0]>=13.9)|(centres[:,0]<=-28.1)
                kinds[end_cover]='plastic_white'
            triangles.extend(points);labels.extend(kinds.tolist())
            partitions.append({'material':tri.get('material'),'bounds_mm':bounds.tolist(),
                               'motor_case_black':bool(motor),'white_axial_end_covers':bool(motor and np.ptp(bounds[:,1])>90)})
    mesh=trimesh.Trimesh(vertices=np.array(triangles).reshape(-1,3),faces=np.arange(len(triangles)*3).reshape(-1,3),process=False)
    destination=R/'assets/openarm_description/meshes/arm/v10/visual/link1_video_color.obj'
    result=colored_obj(source,destination,labels,mesh=mesh);result['cover_and_motor_partitions']=partitions
    return result

def color_openarm_base_plate():
    """Root plate and diagonal braces are aluminium; keep the head shell white."""
    source=R/'assets/head_camera_mount/derived/body_retained.obj'
    scene=trimesh.load(source,force='scene',process=False);meshes=[];labels=[]
    for name,mesh in scene.geometry.items():
        kinds=np.full(len(mesh.faces),'aluminium' if name=='material_2' else 'machined_aluminium',dtype=object)
        if name=='material_0':
            # Original CAD units are mm. The plate is z=0..8, braces z=8..221;
            # the separate printed head housing starts at z=613.
            kinds[mesh.triangles[:,:,2].min(1)>600]='plastic_white'
        meshes.append(mesh);labels.extend(kinds.tolist())
    destination=R/'assets/head_camera_mount/derived/body_retained_video_color.obj'
    return colored_obj(source,destination,labels,mesh=trimesh.util.concatenate(meshes))

def main():
    O.mkdir(parents=True,exist_ok=True)
    source=P.read_bytes();root=ET.fromstring(source);before=copy.deepcopy(root)
    if not (O/'before.urdf').exists():(O/'before.urdf').write_bytes(source)
    edits=[color_gripper_fingers(),color_shoulder_covers(),color_shoulder_outer_shell(),color_openarm_base_plate()]
    # Keep the CAD's black deck, but make the protruding rail/latch metal silver.
    d=R/'assets/ranger_mini_v3/derived';m=trimesh.load(d/'body_01.obj',force='mesh',process=False)
    top=(m.triangles[:,:,2].max(1)>.001)&(m.triangles[:,:,2].min(1)>=-1e-6)
    labels=np.where(top,'machined_aluminium','deck_black').tolist()
    edits.append(colored_obj(d/'body_01.obj',d/'body_01_video_color.obj',labels))
    # The CAD grouped the two 645 mm top rails with black connectors in body_04.
    # Recolor the complete rail triangles above the deck, keeping connectors black.
    m=trimesh.load(d/'body_04.obj',force='mesh',process=False)
    rail=m.triangles[:,:,2].min(1)>=-1e-6
    assert rail.any() and (~rail).any()
    edits.append(colored_obj(d/'body_04.obj',d/'body_04_video_color.obj',np.where(rail,'machined_aluminium','motor_black').tolist()))
    # Isaac's OBJ importer can prefer mesh materials to URDF flat colors.
    # Author matching MTLs on the original visual-only meshes as well.
    flat={'body_00':'chassis_silver_white','body_02':'plastic_white',
          'body_03':'aluminium','body_04':'motor_black',
          'steering_00':'motor_black','wheel_00':'rubber_black','wheel_01':'aluminium'}
    for stem,kind in flat.items():
        path=d/(stem+'.obj');text=path.read_text()
        text=re.sub(r'^(mtllib|usemtl) .*\n','',text,flags=re.M)
        path.write_text('mtllib '+stem+'_video.mtl\nusemtl '+kind+'\n'+text)
        rgb=COLORS[kind];metal=kind=='aluminium'
        (d/(stem+'_video.mtl')).write_text('newmtl '+kind+'\nKd '+' '.join(map(str,rgb))+'\nKs '+('0.55 0.55 0.55' if metal else '0.005 0.005 0.005')+'\nNs '+('100' if metal else '12')+'\nd 1\n')
    # Recover the hand's original metal/black partition on the exact retained STL.
    hand=R/'assets/openarm_description/meshes/ee/openarm_hand/visual/hand.dae'
    tree=ET.parse(hand);centres=[];kinds=[]
    for mesh in tree.findall('c:library_geometries/c:geometry/c:mesh',NS):
        arrays={n.get('id'):np.fromstring(n.find('c:float_array',NS).text,sep=' ').reshape(-1,3)
                for n in mesh.findall('c:source',NS)}
        vertices={n.get('id'):n.find("c:input[@semantic='POSITION']",NS).get('source')[1:]
                  for n in mesh.findall('c:vertices',NS)}
        for tri in mesh.findall('c:triangles',NS):
            inputs=tri.findall('c:input',NS);stride=max(int(n.get('offset','0')) for n in inputs)+1
            inp=next(n for n in inputs if n.get('semantic')=='VERTEX')
            idx=np.fromstring(tri.find('c:p',NS).text,sep=' ',dtype=int).reshape(-1,stride)[:,int(inp.get('offset','0'))]
            pts=arrays[vertices[inp.get('source')[1:]]][idx].reshape(-1,3,3)
            centres.extend(pts.mean(1));kinds.extend(['aluminium' if 'mat_0_010' in tri.get('material') else 'motor_black']*len(pts))
    hd=R/'assets/openarm_d405_wrist_mount/derived';mesh=trimesh.load(hd/'hand_without_old_base.stl',force='mesh',process=False)
    distance,idx=cKDTree(centres).query(mesh.triangles_center)
    assert distance.max()<.002,float(distance.max()) # native CAD units: mm
    edits.append(colored_obj(hd/'hand_without_old_base.stl',hd/'hand_without_old_base_video_color.obj',[kinds[i] for i in idx]))
    for path in (R/'assets/openarm_description').rglob('*.dae'):
        tree=ET.parse(path);changed=False
        for effect in tree.findall('c:library_effects/c:effect',NS):
            diffuse=effect.find('.//c:diffuse/c:color',NS)
            if diffuse is None:continue
            rgb=np.fromstring(diffuse.text,sep=' ')[:3];key=effect.get('id')
            white_shells={'link1.dae':{'mat_0_001-effect'},
                          'link2.dae':{'mat_0_002-effect'},
                          'link3.dae':{'mat_1_003-effect'},
                          'link4.dae':{'mat_0_004-effect'},
                          'link5.dae':{'mat_0_005-effect'}}
            if key in white_shells.get(path.name,set()):kind='plastic_white'
            elif path.name=='body_link0.dae' and key=='mat_3_002-effect':kind='aluminium'
            elif path.name=='link7.dae' and key in ['mat_1_007-effect','mat_0_007-effect']:kind='aluminium'
            elif path.name=='hand.dae' and key=='mat_0_010-effect':kind='aluminium'
            elif rgb.mean()>.8:kind='plastic_white'
            elif rgb.mean()<.3:kind='motor_black'
            else:kind='aluminium'
            diffuse.text=' '.join(map(str,[*COLORS[kind],1]));changed=True
        if changed:
            ET.register_namespace('',NS['c']);tree.write(path,encoding='utf-8',xml_declaration=True)
    color_d435i()
    edit_mtl(R/'assets/openarm_description/meshes/arm/v10/visual/link0.mtl',{'material_0':'motor_black','material_1':'plastic_white'})
    head=R/'assets/head_camera_mount/derived'
    edit_mtl(head/'body_retained.mtl',{'material_0':'plastic_white','material_1':'aluminium','material_2':'aluminium'})
    for name in ['thickened_shell','bracket_main','camera_seat']:edit_mtl(head/(name+'.mtl'),{'material_0':'plastic_white'})
    for link in root.findall('link'):
        name=link.get('name')
        for visual in link.findall('visual'):
            mesh=visual.find('geometry/mesh');file=Path(mesh.get('filename')).name if mesh is not None else ''
            kind=None
            if name=='base_link':kind={'body_00.obj':'chassis_silver_white','body_02.obj':'plastic_white','body_03.obj':'aluminium','body_04.obj':'motor_black'}.get(file)
            if file in ['body_01.obj','body_01_video_color.obj']:
                mesh.set('filename','../ranger_mini_v3/derived/body_01_video_color.obj')
                for mat in visual.findall('material'):visual.remove(mat)
            elif file in ['body_04.obj','body_04_video_color.obj']:
                kind=None
                mesh.set('filename','../ranger_mini_v3/derived/body_04_video_color.obj')
                for mat in visual.findall('material'):visual.remove(mat)
            elif name=='openarm_body_link0':
                mesh.set('filename','../head_camera_mount/derived/body_retained_video_color.obj')
                for mat in visual.findall('material'):visual.remove(mat)
            elif file=='wheel_00.obj':kind='rubber_black'
            elif file=='wheel_01.obj':kind='aluminium'
            elif file=='steering_00.obj':kind='motor_black'
            elif name=='ranger_mini_mount_rails_link':kind='machined_aluminium'
            elif name.endswith(('_d405_mount_base','_d405_mount_bracket')):kind='plastic_white'
            elif name in ['openarm_left_hand','openarm_right_hand']:
                mesh.set('filename','../openarm_d405_wrist_mount/derived/hand_without_old_base_video_color.obj')
                for mat in visual.findall('material'):visual.remove(mat)
            elif name in [f'openarm_{s}_{f}_finger' for s in ['left','right'] for f in ['left','right']]:
                mesh.set('filename','../openarm_d405_wrist_mount/derived/finger_video_color.obj')
                for mat in visual.findall('material'):visual.remove(mat)
            elif name in ['openarm_left_link0','openarm_right_link0']:
                mesh.set('filename','../openarm_description/meshes/arm/v10/visual/link0_video_color.obj')
                for mat in visual.findall('material'):visual.remove(mat)
            elif name in ['openarm_left_link1','openarm_right_link1']:
                mesh.set('filename','../openarm_description/meshes/arm/v10/visual/link1_video_color.obj')
                for mat in visual.findall('material'):visual.remove(mat)
            if kind:
                mat=visual.find('material')
                if mat is None:mat=ET.SubElement(visual,'material',name='video_'+kind)
                color=mat.find('color')
                if color is None:color=ET.SubElement(mat,'color')
                color.set('rgba',' '.join(map(str,[*COLORS[kind],1])))
    # Only visual subtrees may differ. Joint, mass, inertia and collision data match.
    a=copy.deepcopy(before);b=copy.deepcopy(root)
    for node in [a,b]:
        for link in node.findall('link'):
            for visual in link.findall('visual'):link.remove(visual)
    assert signature(a)==signature(b)
    ET.indent(root,space='  ');ET.ElementTree(root).write(P,encoding='utf-8',xml_declaration=True)
    report={'reference_video':str(R.parent/'WeChat_20261107234003.mp4'),
            'ignored':['wires','adhesive tape','laptop on power station'],
            'before_urdf_sha256':hashlib.sha256((O/'before.urdf').read_bytes()).hexdigest(),'result_urdf_sha256':hashlib.sha256(P.read_bytes()).hexdigest(),
            'palette_rgb':COLORS,'scope':'Visual appearance approximated from video illumination; no measured paint codes.',
            'joint_collision_inertia_and_control_unchanged':True,'visual_geometry_checks':edits}
    (O/'color_match.json').write_text(json.dumps(report,indent=2)+'\n');print('VIDEO_COLORS_MATCHED',json.dumps(report),flush=True)

if __name__=='__main__':main()
