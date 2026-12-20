"""Validate the replaced chassis dimensions, preserved payload and steering clearances."""
from pathlib import Path
import hashlib,itertools,json,runpy,xml.etree.ElementTree as ET
import numpy as np
import fcl
import urdf_geometry as g

R=Path(__file__).resolve().parents[1]
P=R/'assets/urdf/medibot_ranger_openarm_scaled_075.urdf'
O=R/'analysis/ranger_mini_v3_replacement'
root=ET.parse(P).getroot()
report=json.loads((O/'replacement.json').read_text())
sha=hashlib.sha256(P.read_bytes()).hexdigest()
assert sha==report['result_urdf_sha256']
measured=g.measure(root)
ground=report['base_link_height_above_ground_m']
arm=root.find("joint[@name='base_link_to_openarm_body_link0']")
assert abs(g.nums(arm.find('origin').get('xyz'))[2]+ground-.325)<1e-10
assert abs(report['front_datum_x_m']-g.nums(arm.find('origin').get('xyz'))[0]-.15)<1e-10
power=root.find("joint[@name='base_link_to_dji_power_mount_plate']/origin")
assert abs(g.nums(power.get('xyz'))[0]-.1123-report['rear_datum_x_m']-.08)<1e-10
assert abs(measured['base_link_height_above_ground_m']-ground)<1e-7
before=ET.parse(O/'payload_baseline.xml').getroot()
def signature(node):return node.tag,dict(node.attrib),[signature(n) for n in node]
preserved=[]
for link in before.findall('link'):
    name=link.get('name')
    if name.startswith(('openarm_','realsense_','dji_')):
        assert signature(link)==signature(root.find(f"link[@name='{name}']")),name
        preserved.append(name)
for link in root.findall('link'):
    name=link.get('name')
    if name=='base_link' or 'steering' in name or name in [f'{s}_wheel_link' for s in ['fr','fl','rl','rr']]:
        for mesh in link.findall('.//mesh'):
            assert 'ranger_mini_v3/derived/' in mesh.get('filename')
            assert mesh.get('scale')=='1 1 1'
screen=runpy.run_path(str(R/'scripts/validate_robot_collision_geometry.py'))
fk,shapes,find,adj=[screen[k] for k in ['fk','shapes','find','adjacent']]
opened={f'openarm_{s}_finger_joint{i}':.03 for s in ['left','right'] for i in [1,2]}
steering=[j.get('name') for j in root.findall('joint') if 'steering' in j.get('name')]
patterns=[(f'all_{a:.3f}',dict.fromkeys(steering,float(a))) for a in np.linspace(-2.1,2.1,43)]
for name in steering:
    patterns.extend((f'{name}_{a:.3f}',{name:float(a)}) for a in np.linspace(-2.1,2.1,15))
hits=[];min_distance=float('inf')
for case,q in patterns:
    frames=fk({**opened,**q})
    objects={}
    for name,parts in shapes.items():
        objects[name]=[]
        for shape,t,_ in parts:
            T=frames[name]@t
            objects[name].append(fcl.CollisionObject(shape,fcl.Transform(T[:3,:3],T[:3,3])))
    # Only chassis pairs vary; full arm motions have a separate 25-pose screen.
    moving=[n for n in objects if 'steering' in n or n in [f'{s}_wheel_link' for s in ['fr','fl','rl','rr']]]
    for a,b in itertools.combinations(objects,2):
        if a not in moving and b not in moving:continue
        if find(a)==find(b) or frozenset([find(a),find(b)]) in adj:continue
        for aa,bb in itertools.product(objects[a],objects[b]):
            result=fcl.CollisionResult()
            fcl.collide(aa,bb,fcl.CollisionRequest(num_max_contacts=1,enable_contact=True),result)
            if result.is_collision:
                depth=max((c.penetration_depth for c in result.contacts),default=0)
                if depth>.00005:hits.append({'case':case,'a':a,'b':b,'penetration_m':float(depth)})
            else:
                distance=fcl.distance(aa,bb,fcl.DistanceRequest(),fcl.DistanceResult())
                if distance>=0:min_distance=min(min_distance,distance)
result={'urdf_sha256':sha,'all_asset_paths_and_tree_valid':True,
    'payload_links_preserved':preserved,'payload_link_count_preserved':len(preserved),
    'ground_spawn_base_link_z_m':ground,'mounting_plane_world_z_m':.325,
    'overall_visual_height_m':measured['visual']['height_m'],
    'chassis_mass_kg_excluding_adapter':sum(float(root.find(f"link[@name='{n}']/inertial/mass").get('value')) for n in ['base_link']+[f'{s}_wheel_link' for s in ['fr','fl','rl','rr']]+['fr_steering_link']+[f'{s}_steering_wheel_link' for s in ['fl','rl','rr']]),
    'steering_sampled_poses':len(patterns),'steering_range_rad':[-2.1,2.1],
    'non_adjacent_chassis_collisions':hits,'minimum_sampled_clearance_m':min_distance,
    'scope':'Geometric sampled steering clearance; fixed and directly adjacent bodies excluded; not exhaustive full robot workspace proof.',
    'measured':measured}
assert result['chassis_mass_kg_excluding_adapter']==73
(O/'geometry_validation.json').write_text(json.dumps(result,indent=2))
print('MINI_V3_GEOMETRY',len(patterns),'steering poses;',len(hits),'collisions;',len(preserved),'payload links preserved;', 'ground',ground,flush=True)
assert not hits,hits[:10]
