"""Export physical collision bounds for full-robot contact verification, no GPU."""
from pathlib import Path
import hashlib,json,sys,itertools
import numpy as np
import trimesh
HERE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(HERE/'src'))
sys.path.insert(0,str(HERE.parent/'scripts'))
from medibot_lowlevel.model import Model
from urdf_geometry import origin

def main():
    model=Model();parts=[]
    for link in model.root.findall('link'):
        for collision in link.findall('collision'):
            mesh=collision.find('geometry/mesh')
            if mesh is not None:
                path=(model.path.parent/mesh.get('filename')).resolve()
                bounds=trimesh.load(path,force='mesh').bounds
                bounds=bounds*np.fromstring(mesh.get('scale','1 1 1'),sep=' ')
            else:
                size=np.fromstring(collision.find('geometry/box').get('size'),sep=' ');bounds=np.array([-size/2,size/2])
            corners=list(itertools.product(*zip(bounds[0],bounds[1])))
            parts.append({'link':link.get('name'),'name':collision.get('name',''),
                'origin':origin(collision.find('origin')).tolist(),'corners':corners})
    data={'physical_urdf_sha256':hashlib.sha256(model.path.read_bytes()).hexdigest(),'parts':parts}
    (HERE/'generated/collision_bounds.json').write_text(json.dumps(data));print('COLLISION_BOUNDS_GENERATED',len(parts))

if __name__=='__main__':main()
