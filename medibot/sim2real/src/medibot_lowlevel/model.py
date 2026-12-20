"""Load the runtime model once; bind joints by name, never importer order."""
from dataclasses import dataclass
from pathlib import Path
import json, math, xml.etree.ElementTree as ET
import numpy as np

MEDIBOT = Path(__file__).resolve().parents[3]
SIM2REAL = MEDIBOT/'sim2real'

def load_config(path=None):
    return json.loads(Path(path or SIM2REAL/'config/robot.json').read_text())

ARM_NAMES = {s:tuple(f'openarm_{s}_joint{i}' for i in range(1,8)) for s in ('left','right')}
FINGER_NAMES = {s:f'openarm_{s}_finger_joint1' for s in ('left','right')}
CONTROLLED_ARM_NAMES = ARM_NAMES['left']+(FINGER_NAMES['left'],)+ARM_NAMES['right']+(FINGER_NAMES['right'],)
SIDES = ('fr','fl','rl','rr')

@dataclass(frozen=True)
class Joint:
    name: str
    kind: str
    parent: str
    child: str
    xyz: tuple
    rpy: tuple
    axis: tuple
    lower: float
    upper: float
    velocity: float
    effort: float
    mimic: str | None
    multiplier: float = 1.
    offset: float = 0.

class Model:
    def __init__(self, config=None):
        self.config = config or load_config()
        self.path = MEDIBOT/self.config['urdf']
        self.root = ET.parse(self.path).getroot()
        self.joints = {}
        self.links = {l.get('name') for l in self.root.findall('link')}
        for node in self.root.findall('joint'):
            limit = node.find('limit');origin=node.find('origin');axis=node.find('axis');mimic=node.find('mimic')
            def nums(text): return tuple(map(float,text.split()))
            j=Joint(node.get('name'),node.get('type'),node.find('parent').get('link'),node.find('child').get('link'),
                nums(origin.get('xyz','0 0 0')) if origin is not None else (0.,0.,0.),
                nums(origin.get('rpy','0 0 0')) if origin is not None else (0.,0.,0.),
                nums(axis.get('xyz')) if axis is not None else (0.,0.,0.),
                float(limit.get('lower','-inf')) if limit is not None else -math.inf,
                float(limit.get('upper','inf')) if limit is not None else math.inf,
                float(limit.get('velocity','inf')) if limit is not None else math.inf,
                float(limit.get('effort','0')) if limit is not None else 0.,
                mimic.get('joint') if mimic is not None else None,
                float(mimic.get('multiplier','1')) if mimic is not None else 1.,
                float(mimic.get('offset','0')) if mimic is not None else 0.)
            assert j.name not in self.joints
            self.joints[j.name]=j
        self.moving = tuple(n for n,j in self.joints.items() if j.kind!='fixed')
        self.independent = tuple(n for n in self.moving if not self.joints[n].mimic)
        self.steering_names = tuple('fr_steering_joint' if s=='fr' else s+'_steering_wheel_joint' for s in SIDES)
        self.wheel_names = tuple(s+'_wheel_joint' for s in SIDES)
        self.wheel_xy = np.array([self.joints[n].xyz[:2] for n in self.steering_names])
        self.wheel_radius = float(self.config['base']['wheel_radius_m'])
        self._validate()

    def _validate(self):
        assert len(self.moving)==26 and len(self.independent)==24
        assert set(CONTROLLED_ARM_NAMES).issubset(self.independent)
        for side in ARM_NAMES:
            main=FINGER_NAMES[side];follower=f'openarm_{side}_finger_joint2'
            assert self.joints[follower].mimic==main
            assert self.joints[follower].multiplier==1 and self.joints[follower].offset==0
        for name in self.steering_names:
            assert np.allclose(self.joints[name].axis,(0,0,-1))
        for name in self.wheel_names:
            assert np.allclose(self.joints[name].axis,(0,1,0))
        assert np.isclose(np.ptp(self.wheel_xy[:,0]),self.config['base']['model_wheelbase_m'])
        assert np.isclose(np.ptp(self.wheel_xy[:,1]),self.config['base']['model_track_m'])
        children={j.child for j in self.joints.values()}
        assert self.links-children=={'base_link'}
        for mesh in self.root.findall('.//mesh'):
            path=(self.path.parent/mesh.get('filename')).resolve()
            assert path.is_relative_to(MEDIBOT/'assets') and path.is_file(),path

    def bind(self, imported_names):
        assert len(imported_names)==len(set(imported_names))
        assert set(imported_names)==set(self.moving),(set(imported_names)^set(self.moving))
        return {n:i for i,n in enumerate(imported_names)}

    def fk(self,positions):
        def rpy_matrix(rpy):
            r,p,y=rpy;cr,sr=math.cos(r),math.sin(r);cp,sp=math.cos(p),math.sin(p);cy,sy=math.cos(y),math.sin(y)
            return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
                [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])
        frames={'base_link':np.eye(4)};pending=list(self.joints.values())
        while pending:
            rest=[]
            for j in pending:
                if j.parent not in frames:rest.append(j);continue
                origin=np.eye(4);origin[:3,:3]=rpy_matrix(j.rpy);origin[:3,3]=j.xyz
                value=positions.get(j.name,positions.get(j.mimic,0)*j.multiplier+j.offset if j.mimic else 0.)
                motion=np.eye(4);axis=np.array(j.axis)
                if j.kind in ('revolute','continuous'):
                    x,y,z=axis;K=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
                    motion[:3,:3]=np.eye(3)+math.sin(value)*K+(1-math.cos(value))*(K@K)
                elif j.kind=='prismatic':motion[:3,3]=axis*value
                frames[j.child]=frames[j.parent]@origin@motion
            assert len(rest)<len(pending),'Invalid joint tree'
            pending=rest
        return frames

    def validate_position_command(self,names,positions):
        if len(names)!=len(positions) or not names or len(names)!=len(set(names)):
            raise ValueError('Position command requires equal nonempty unique name/value lists')
        result={}
        for name,value in zip(names,positions):
            if name not in CONTROLLED_ARM_NAMES:raise ValueError(f'Unsupported arm/gripper joint {name}')
            value=float(value);j=self.joints[name]
            if not math.isfinite(value):raise ValueError(f'Non-finite command for {name}')
            maximum=min(j.upper,self.config['gripper']['open_m']) if name in FINGER_NAMES.values() else j.upper
            # Controllers seed hold targets from measured state. Micrometre-scale
            # PhysX compliance at the open stop must be clipped, not drop all 16
            # joints in an otherwise valid initial hold packet.
            if not j.lower-1e-5<=value<=maximum+1e-5:raise ValueError(f'Out-of-limit command for {name}: {value}')
            result[name]=min(max(value,j.lower),maximum)
        return result
