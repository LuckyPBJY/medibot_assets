"""Per-ward patient and furnishing variants, without moving furniture or arms.

Keep source textures and cloth/wood normal details. Head-only shape variations
affect the same mesh used for visual and static contact; hands/body stay exact.
"""
import numpy as np
import trimesh
from pxr import Usd,UsdGeom,UsdShade,Sdf,Gf

VARIANTS=[
    dict(name='teal_birch',blanket=(.21,.43,.48),sleepwear=(.38,.59,.67),linen=(.87,.91,.91),wood=(.54,.37,.20),skin=(1.,1.,1.),chair=(1.,1.,1.),cup=(.82,.85,.84),face_width=0.,face_length=0.),
    dict(name='blue_walnut',blanket=(.30,.39,.62),sleepwear=(.58,.51,.66),linen=(.90,.88,.82),wood=(.30,.18,.10),skin=(.90,.83,.76),chair=(1.05,.93,.85),cup=(.30,.49,.63),face_width=.08,face_length=.025),
    dict(name='plum_greywood',blanket=(.48,.32,.42),sleepwear=(.68,.60,.47),linen=(.88,.86,.92),wood=(.36,.34,.30),skin=(1.08,1.04,1.),chair=(.85,1.15,.95),cup=(.57,.36,.30),face_width=-.06,face_length=-.02),
    dict(name='sage_maple',blanket=(.30,.49,.38),sleepwear=(.38,.61,.50),linen=(.85,.92,.88),wood=(.60,.46,.28),skin=(.72,.67,.62),chair=(1.12,.90,1.08),cup=(.32,.53,.39),face_width=.04,face_length=-.035),
]

def apply(stage,source,ward_path,index,make_material):
    v=VARIANTS[index]
    colors={'Woven_hospital_blanket':v['blanket'],'Patient_pale_blue_sleepwear':v['sleepwear'],
            'Clean_cotton_bedding':v['linen'],'Birch_cabinet_fronts':v['wood']}
    for name,color in colors.items():
        shader=UsdShade.Shader(stage.GetPrimAtPath(ward_path+'/_materials/'+name+'/Principled_BSDF'))
        assert shader,name
        shader.GetInput('diffuseColor').Set(Gf.Vec3f(*color))
    for name,color in [('trans__organic__asianfemaleskin',v['skin']),('MI_Chair_01a',v['chair'])]:
        shader=UsdShade.Shader(stage.GetPrimAtPath(ward_path+'/_materials/'+name+'/Image_Texture'))
        assert shader,name
        shader.CreateInput('scale',Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*color,1))
    cup=make_material(stage,'Cup_'+ward_path.split('/')[-1],v['cup'],.3,0)
    for name in ['Drinking_cup','Bedside_water_bottle_sealed_cap']:
        for child in Usd.PrimRange(stage.GetPrimAtPath(ward_path+'/'+name)):
            if child.IsA(UsdGeom.Mesh) and not child.GetName().startswith('Collision'):
                UsdShade.MaterialBindingAPI.Apply(child).Bind(cup)
    xcache=UsdGeom.XformCache();deformation=[]
    original=source.GetPrimAtPath('/World/Patient_trans__organic__asianfemaleskin')
    for prim in Usd.PrimRange(original):
        if not prim.IsA(UsdGeom.Mesh):continue
        src=UsdGeom.Mesh(prim);points=np.array(src.GetPointsAttr().Get());T=np.array(xcache.GetLocalToWorldTransform(prim)).T
        world=points@T[:3,:3].T+T[:3,3]
        weight=np.clip((world[:,1]-2.42)/.10,0,1);weight=weight*weight*(3-2*weight)
        weight*=np.clip((.18-np.abs(world[:,0]+.8))/.03,0,1)
        changed=world.copy();changed[:,0]+=(world[:,0]+.8)*v['face_width']*weight
        changed[:,1]+=(world[:,1]-2.60)*v['face_length']*weight
        mask=weight>0;new_points=points.copy();inv=np.linalg.inv(T)
        new_points[mask]=(changed[mask]@inv[:3,:3].T+inv[:3,3]).astype(points.dtype)
        target=stage.GetPrimAtPath(ward_path+str(prim.GetPath())[len('/World'):]);mesh=UsdGeom.Mesh(target)
        mesh.GetPointsAttr().Set(new_points.tolist());mesh.CreateExtentAttr([Gf.Vec3f(*map(float,new_points.min(0))),Gf.Vec3f(*map(float,new_points.max(0)))])
        # Recompute smooth normals for the small head deformation, preserving UVs.
        indices=list(src.GetFaceVertexIndicesAttr().Get());cursor=0;faces=[]
        for count in src.GetFaceVertexCountsAttr().Get():
            f=indices[cursor:cursor+count];cursor+=count;faces.extend([[f[0],f[j],f[j+1]] for j in range(1,count-1)])
        normals=trimesh.Trimesh(vertices=new_points,faces=faces,process=False).vertex_normals
        mesh.GetNormalsAttr().Set(normals.tolist());mesh.SetNormalsInterpolation('vertex')
        assert np.array_equal(new_points[~mask],points[~mask])
        displacement=np.linalg.norm(changed-world,axis=1)
        deformation.append({'mesh':str(target.GetPath()),'head_vertices':int(mask.sum()),'max_head_displacement_m':float(displacement.max()),'body_arms_hands_unchanged':True})
    stage.GetPrimAtPath(ward_path).SetCustomDataByKey('appearanceVariant',v['name'])
    return {**v,'head_variation':deformation,'furniture_positions_and_dimensions_unchanged':True}
