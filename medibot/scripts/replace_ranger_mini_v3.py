"""Install the hardware project's Ranger Mini 3.0 with local, metre-normalized assets.

Vendor CAD has inconsistent COLLADA units. Bake graph transforms before applying the
vendor wheel/steering factor 10; the body's numeric coordinates already are metres.
Mass distribution, collision compounds and mounting shims are simulation estimates.
"""
from pathlib import Path
import copy, hashlib, json, os, xml.etree.ElementTree as ET
import numpy as np
import trimesh

R = Path(__file__).resolve().parents[1]
P = R / 'assets/urdf/medibot_ranger_openarm_scaled_075.urdf'
D = R / 'assets/ranger_mini_v3/derived'
O = R / 'analysis/ranger_mini_v3_replacement'
D.mkdir(exist_ok=True); O.mkdir(exist_ok=True)

def vec(x):
    return ' '.join(format(float(v), '.12g') for v in x)

def load_parts(filename, factor):
    scene = trimesh.load(R/'assets/ranger_mini_v3/meshes'/filename, force='scene')
    out = []
    for node in scene.graph.nodes_geometry:
        transform, key = scene.graph[node]
        part = scene.geometry[key].copy()
        colors = np.asarray(part.visual.to_color().vertex_colors).reshape(-1,4)
        color = np.median(colors, axis=0).astype(int)
        part.apply_transform(transform); part.vertices *= factor
        out.append((part, tuple(color)))
    return out

def save_visuals(parts, prefix):
    groups = {}
    for m, color in parts:
        groups.setdefault(color, []).append(m)
    out = []
    for i, (color, meshes) in enumerate(groups.items()):
        mesh = trimesh.util.concatenate(meshes)
        # Materials are explicit in URDF, so external texture paths are unnecessary.
        name = f'{prefix}_{i:02}.obj'
        (D/name).write_text(trimesh.exchange.obj.export_obj(mesh, include_color=False,
            include_texture=False, include_normals=True, digits=10))
        out.append((name, np.array(color)/255))
    return out

def hull(mesh, name):
    part = mesh.convex_hull
    if len(part.vertices) > 240:
        part = part.simplify_quadric_decimation(face_count=180).convex_hull
    # STL is float32: build the final hull from exactly those coordinates.
    part = trimesh.Trimesh(vertices=part.vertices.astype(np.float32), faces=part.faces).convex_hull
    part.export(D/name)
    check = trimesh.load(D/name, force='mesh')
    assert check.is_convex and check.is_watertight and len(check.vertices) <= 255
    return name

def geometry(link, kind, name, xyz=(0,0,0), rpy=(0,0,0), mesh=None, size=None, color=None):
    node = ET.SubElement(link, kind, {'name':name})
    ET.SubElement(node, 'origin', {'xyz':vec(xyz), 'rpy':vec(rpy)})
    geom = ET.SubElement(node, 'geometry')
    if mesh:
        ET.SubElement(geom, 'mesh', {'filename':'../ranger_mini_v3/derived/'+mesh,'scale':'1 1 1'})
    else:
        ET.SubElement(geom, 'box', {'size':vec(size)})
    if color is not None:
        mat = ET.SubElement(node, 'material', {'name':'mini_v3_'+name})
        ET.SubElement(mat, 'color', {'rgba':vec(color)})

def inertia(link, mass, center, dims):
    node = ET.SubElement(link, 'inertial')
    ET.SubElement(node, 'origin', {'xyz':vec(center),'rpy':'0 0 0'})
    ET.SubElement(node, 'mass', {'value':str(mass)})
    x,y,z = dims
    ET.SubElement(node, 'inertia', {'ixx':str(mass*(y*y+z*z)/12),
        'iyy':str(mass*(x*x+z*z)/12),'izz':str(mass*(x*x+y*y)/12),
        'ixy':'0','ixz':'0','iyz':'0'})

def main():
    source = P.read_bytes(); root = ET.fromstring(source)
    before = copy.deepcopy(root)
    backup = O/'payload_baseline.xml'
    if not backup.exists():
        payload = ET.Element('payload_baseline')
        for link in root.findall('link'):
            if link.get('name').startswith(('openarm_','realsense_','dji_')):
                payload.append(copy.deepcopy(link))
        ET.indent(payload,space='  ')
        ET.ElementTree(payload).write(backup,encoding='utf-8',xml_declaration=True)
    body = load_parts('ranger_base.dae', 1)
    # Center the 720 mm main housing; connectors retain their true overhangs.
    shift = .005518913269042969
    for m,_ in body: m.apply_translation((shift,0,0))
    steering = load_parts('steering_wheel.dae', 10)
    wheels = load_parts('wheel_v3.dae', 10)
    tire = wheels[0][0]
    tire_center = tire.bounds.mean(0)
    for m,_ in wheels: m.apply_translation(-tire_center)
    radius = float(np.linalg.norm(tire.vertices[:,[0,2]],axis=1).max())
    ground = .22 + radius
    shim = .325 - ground
    assert 0 < shim < .01, (ground,shim)
    visuals = {k:save_visuals(v,k) for k,v in [('body',body),('steering',steering),('wheel',wheels)]}
    steer_mesh = trimesh.util.concatenate([m for m,_ in steering])
    steer_collision = hull(steer_mesh, 'steering_convex.stl')
    # Tire cylinder along Y; include the motor and endcap as independent hulls.
    ylo,yhi = tire.bounds[:,1]
    tire_hull = trimesh.creation.cylinder(radius=radius, height=yhi-ylo, sections=96)
    transform = trimesh.transformations.rotation_matrix(np.pi/2,[1,0,0])
    tire_hull.apply_transform(transform); tire_hull.apply_translation((0,(ylo+yhi)/2,0))
    wheel_collision = [hull(tire_hull,'tire_convex.stl')]
    wheel_collision += [hull(m,f'wheel_hardware_{i}.stl') for i,(m,_) in enumerate(wheels[1:])]
    names = ['base_link']
    names += [f'{s}_wheel_link' for s in ['fr','fl','rl','rr']]
    names += ['fr_steering_link']+[f'{s}_steering_wheel_link' for s in ['fl','rl','rr']]
    links = {l.get('name'):l for l in root.findall('link')}
    for name in names:
        for child in list(links[name]): links[name].remove(child)
    base = links['base_link']
    inertia(base, 37, (0,0,-.109), (.72,.5,.218))
    for file,color in visuals['body']:
        geometry(base,'visual',file,mesh=file,color=color)
    # Upper housing plus a cross/spine beneath it retain four wheel steering wells.
    boxes = [((0,0,-.0375),(.72,.5,.075)),
             ((0,0,-.1465),(.27,.486,.143)),
             ((-.2475,0,-.1465),(.225,.15,.143)),
             ((.2475,0,-.1465),(.225,.15,.143))]
    for i,(xyz,size) in enumerate(boxes):
        geometry(base,'collision',f'mini_housing_{i}',xyz=xyz,size=size)
    # Hardware above the deck: latch parts must remain solid for contact planning.
    top_parts = 0
    for i,(m,_) in enumerate(body):
        if m.bounds[0,2] >= -.001 and m.bounds[1,2] > .002:
            geometry(base,'collision',f'top_hardware_{i}',mesh=hull(m,f'top_hardware_{i}.stl'))
            top_parts += 1
    # Retain historical names so existing controller references remain valid.
    for side in ['fr','fl','rl','rr']:
        right = side.endswith('r'); front = side.startswith('f')
        sn = 'fr_steering_link' if side=='fr' else f'{side}_steering_wheel_link'
        sl = links[sn]; wl = links[f'{side}_wheel_link']
        srpy = (0,0,0 if right else np.pi)
        wrpy = (np.pi if right else 0,0,0)
        sm = steer_mesh.copy();sm.apply_transform(trimesh.transformations.euler_matrix(*srpy))
        inertia(sl, 1, sm.bounds.mean(0), sm.extents)
        # Estimate a complete wheel+motor as a uniform disk, with its axle along Y.
        inode=ET.SubElement(wl,'inertial');ET.SubElement(inode,'origin',{'xyz':'0 0 0','rpy':'0 0 0'})
        ET.SubElement(inode,'mass',{'value':'8'})
        cross=8*(3*radius**2+.08**2)/12
        ET.SubElement(inode,'inertia',{'ixx':str(cross),'iyy':str(4*radius**2),
            'izz':str(cross),'ixy':'0','ixz':'0','iyz':'0'})
        for kind,link,rotation in [('steering',sl,srpy),('wheel',wl,wrpy)]:
            for file,color in visuals[kind]:
                geometry(link,'visual',file,mesh=file,rpy=rotation,color=color)
        geometry(sl,'collision',f'{side}_steering',mesh=steer_collision,rpy=srpy)
        for i,file in enumerate(wheel_collision):
            geometry(wl,'collision',f'{side}_wheel_{i}',mesh=file,rpy=wrpy)
        sjname = 'fr_steering_joint' if side=='fr' else f'{side}_steering_wheel_joint'
        sj = root.find(f"joint[@name='{sjname}']")
        sj.find('origin').set('xyz',vec((.247 if front else -.247,-.185 if right else .185,-.1)))
        sj.find('origin').set('rpy','0 0 0');sj.find('axis').set('xyz','0 0 -1')
        sj.find('limit').attrib.update(lower='-2.1',upper='2.1',effort='5',velocity='6.28')
        wj = root.find(f"joint[@name='{side}_wheel_joint']")
        wj.find('origin').attrib.update(xyz='0 0 -0.12',rpy='0 0 0')
        wj.find('axis').set('xyz','0 1 0')
        if wj.find('limit') is None:
            ET.SubElement(wj,'limit',{'effort':'20','velocity':'19.93'})
        ET.SubElement(wj,'dynamics',{'damping':'0.02','friction':'0'}) if wj.find('dynamics') is None else None
    # Thin adapter strips place the payload plane at the user's measured 325 mm.
    rail = root.find("link[@name='ranger_mini_mount_rails_link']")
    if rail is not None: root.remove(rail)
    joint = root.find("joint[@name='base_link_to_ranger_mini_mount_rails']")
    if joint is not None: root.remove(joint)
    rail = ET.SubElement(root,'link',{'name':'ranger_mini_mount_rails_link'})
    inertia(rail,2*.61*.02*shim*2700,(0,0,shim/2),(.61,.17,shim))
    for y in [-.075,.075]:
        for kind in ['visual','collision']:
            geometry(rail,kind,'mount_strip_'+str(y),xyz=(0,y,shim/2),size=(.61,.02,shim),
                     color=(.5,.54,.59,1) if kind=='visual' else None)
    joint=ET.SubElement(root,'joint',{'name':'base_link_to_ranger_mini_mount_rails','type':'fixed'})
    ET.SubElement(joint,'parent',{'link':'base_link'});ET.SubElement(joint,'child',{'link':rail.get('name')})
    ET.SubElement(joint,'origin',{'xyz':'0 0 0','rpy':'0 0 0'})
    # Preserve the requested gaps to the actual front/rear visual envelope.
    body_bounds=trimesh.util.concatenate([m for m,_ in body]).bounds
    rear,front=map(float,body_bounds[:,0])
    arm_xyz=(front-.15,0,shim)
    power_xyz=(rear+.08+.1123,0,shim)
    attachments={'base_link_to_openarm_body_link0':arm_xyz,'base_link_to_dji_power_mount_plate':power_xyz}
    for name,xyz in attachments.items():
        root.find(f"joint[@name='{name}']/origin").set('xyz',vec(xyz))
    changed_joints=set(attachments)|{'fr_steering_joint'}|{f'{s}_steering_wheel_joint' for s in ['fl','rl','rr']}|{f'{s}_wheel_joint' for s in ['fr','fl','rl','rr']}
    def sig(e): return e.tag,dict(e.attrib),[sig(c) for c in e]
    for old in before:
        name=old.get('name')
        if old.tag=='link' and name not in names and name!='ranger_mini_mount_rails_link':
            assert sig(old)==sig(root.find(f"link[@name='{name}']")),name
        if old.tag=='joint' and name not in changed_joints and name!='base_link_to_ranger_mini_mount_rails':
            assert sig(old)==sig(root.find(f"joint[@name='{name}']")),name
    ET.indent(root,space='  ')
    pending=P.with_suffix('.urdf.pending');ET.ElementTree(root).write(pending,encoding='utf-8',xml_declaration=True)
    os.replace(pending,P)
    report={'source_urdf_sha256':hashlib.sha256(source).hexdigest(),
        'baseline_payload_sha256':hashlib.sha256(backup.read_bytes()).hexdigest(),
        'result_urdf_sha256':hashlib.sha256(P.read_bytes()).hexdigest(),
        'hardware_reference':'Medibot_openarm/README.md: Ranger Mini 3.0 / ranger_mini_v3',
        'upstream_url':'https://github.com/agilexrobotics/ugv_gazebo_sim',
        'upstream_commit':'27633a956c845903ee630538afeb17fe70afdd84',
        'official_product_url':'https://global.agilex.ai/products/ranger-mini-3',
        'nominal_housing_dimensions_m':[.72,.5,.345],
        'wheelbase_m':.494,'wheel_track_m':.370,'stock_chassis_mass_kg':73,
        'mass_inertia_policy':'73 kg nominal stock total; 8 kg per wheel/motor and 1 kg per steering module retained from vendor example, remaining 37 kg housing; inertias estimated, not identified hardware values.',
        'wheel_collision_radius_m':radius,'base_link_height_above_ground_m':ground,
        'mounting_plane_height_above_ground_m':.325,'mounting_shim_thickness_m':shim,
        'mounting_shim_policy':'Two approximate adapter strips reconcile vendor CAD deck height with user-measured payload plane; not vendor CAD parts.',
        'arm_root_front_gap_m':.15,'power_interface_rear_gap_m':.08,
        'front_datum_x_m':front,'rear_datum_x_m':rear,
        'longitudinal_datum':'Actual chassis visual envelope, including bumper and connector overhangs; main housing is 720 mm long.',
        'arm_root_xyz_m':arm_xyz,'power_plate_xyz_m':power_xyz,
        'body_visual_bounds_m':trimesh.util.concatenate([m for m,_ in body]).bounds.tolist(),
        'collision_policy':'Upper housing plus lower cross/spine with steering wells, top latches as convex hulls, steering hulls, separate tire/motor/endcap hulls. Approximation, not exact CAD solid.',
        'top_hardware_collision_parts':top_parts,
        'corrections':['Normalize COLLADA units into metre OBJ/STL','Symmetric 494 mm wheelbase / 370 mm track instead of erroneous asymmetric vendor RR origin','Recenter wheel CAD on tire axle and use exact pi for mirrored visuals','Replace vendor 1 mm steering placeholder and 90 mm tire collision radius'],
        'other_payload_links_and_internal_joints_preserved':True,
        'source_mesh_sha256':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (R/'assets/ranger_mini_v3/meshes').glob('*.dae')}}
    (O/'replacement.json').write_text(json.dumps(report,indent=2))
    opt=R/'analysis/robot_collision/optimization.json'
    if opt.exists():
        data=json.loads(opt.read_text());data['result_sha256']=report['result_urdf_sha256']
        data['collision_parts_by_link']={l.get('name'):len(l.findall('collision')) for l in root.findall('link')}
        data['total_collision_parts']=sum(data['collision_parts_by_link'].values())
        data['chassis_replacement_report']='analysis/ranger_mini_v3_replacement/replacement.json'
        data['visuals_inertials_joints_unchanged']=False
        data['preservation_scope']='Payload links and internal joints preserved; chassis replacement intentionally changes Ranger visuals, inertias, collisions, joint origins and attachment transforms.'
        data['validation_pending']=True
        data['historical_decomposition_note']='Legacy full-size Ranger assets and decomposition entries have been removed; current inventory is collision_parts_by_link and URDF.'
        opt.write_text(json.dumps(data,indent=2))
    print('RANGER_MINI_V3_INSTALLED',json.dumps({k:report[k] for k in ['result_urdf_sha256','base_link_height_above_ground_m','mounting_shim_thickness_m','top_hardware_collision_parts']}),flush=True)

if __name__=='__main__': main()
