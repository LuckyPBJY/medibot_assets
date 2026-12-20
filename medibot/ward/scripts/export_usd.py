"""Export evaluated mesh geometry + UsdPreviewSurface textures for Isaac Sim."""
import bpy,json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
scene=bpy.context.scene;scene.frame_set(1)
dg=bpy.context.evaluated_depsgraph_get()
for o in list(bpy.data.objects):
 if o.type in ('MESH','CURVE','FONT'):
  ev=o.evaluated_get(dg);me=bpy.data.meshes.new_from_object(ev,depsgraph=dg)
  if o.type!='MESH':
   new=bpy.data.objects.new(o.name+'_Mesh',me)
   for c in o.users_collection:c.objects.link(new)
   new.matrix_world=o.matrix_world.copy();name=o.name;bpy.data.objects.remove(o,do_unlink=True);new.name=name
  else:o.modifiers.clear();o.data=me
# Camera trajectory remains in the .blend. USD carries all six inspection cameras plus first-frame walkthrough view.
bpy.ops.wm.usd_export(filepath=str(ROOT/'standard_patient_ward.usdc'),check_existing=False,
 export_animation=False,export_hair=False,export_materials=True,generate_preview_surface=True,
 generate_materialx_network=False,export_textures_mode='NEW',overwrite_textures=True,
 relative_paths=True,root_prim_path='/World',export_custom_properties=True,
 export_curves=False,export_meshes=True,export_lights=True,export_cameras=True,
 convert_scene_units='METERS',meters_per_unit=1.0,export_subdivision='IGNORE')
print('USD_EXPORT_COMPLETE',flush=True)
