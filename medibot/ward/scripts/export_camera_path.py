"""Export the evaluated Blender inspection camera for the Isaac Sim video."""
import bpy,json
from pathlib import Path
R=Path(__file__).resolve().parents[1];s=bpy.context.scene;c=bpy.data.objects['Ward_walkthrough'];frames=[]
for i in range(1,481):
 s.frame_set(i);M=c.matrix_world
 frames.append({'frame':i,'position':list(M.translation),'quaternion_wxyz':list(M.to_quaternion()),'lens_mm':c.data.lens})
(R/'output/camera_path.json').write_text(json.dumps(frames))
print('CAMERA_PATH_EXPORTED',len(frames))
