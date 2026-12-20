"""Synchronized optical-frame and overhead cameras for the hospital delivery task."""
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation
from pxr import UsdGeom, Gf
import omni.replicator.core as rep


class DeliveryViews:
    def __init__(self, runtime, head_pitch=73, head_width=448):
        self.follow = 0.0
        self.head_pitch = head_pitch
        self.runtime = runtime
        self.views = []
        self.font = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc', 20)
        self.labels = ['D435i  头部', 'D405  左腕 LEFT', 'D405  右腕 RIGHT']
        self.optics = ['realsense_' + name + '_color_optical_frame'
                       for name in ['head_d435i', 'left_d405', 'right_d405']]
        for name, size, fov in [('Overhead', (1920,1080), 60), ('Head', (head_width,head_width*5//8), 74),
                                ('LeftWrist', (448,280), 90), ('RightWrist', (448,280), 90)]:
            cam = UsdGeom.Camera.Define(runtime.stage, '/DeliveryViews/' + name)
            cam.CreateHorizontalApertureAttr(36)
            cam.CreateVerticalApertureAttr(36 * size[1] / size[0])
            cam.CreateFocalLengthAttr(18 / np.tan(np.deg2rad(fov / 2)))
            cam.CreateClippingRangeAttr(Gf.Vec2f(.012 if name != 'Overhead' else .03, 60))
            op = UsdGeom.Xformable(cam).AddTransformOp()
            product = rep.create.render_product(str(cam.GetPath()), size)
            annotator = rep.AnnotatorRegistry.get_annotator('rgb')
            annotator.attach([product])
            self.views.append((op, product, annotator))

    def capture(self, warm=1):
        r = self.runtime
        position, quat = r.robot.get_world_poses()
        base = np.eye(4)
        base[:3, :3] = Rotation.from_quat(quat[0,[1,2,3,0]]).as_matrix()
        base[:3, 3] = position[0]
        frames = r.model.fk(dict(zip(r.names, r.robot.get_joint_positions()[0])))
        w=self.follow
        eye = base @ [.83-1.18*w, .19+.21*w, 1.62+.23*w, 1]
        target = base @ [.425+.785*w, .19+.21*w, .36-.07*w, 1]
        self.views[0][0].GetAttr().GetPrim().GetAttribute('focalLength').Set(float(18 / np.tan(np.deg2rad(30+12*w))))
        up = base[:3,0]
        self.views[0][0].Set(Gf.Matrix4d().SetLookAt(
            Gf.Vec3d(*eye[:3]), Gf.Vec3d(*target[:3]), Gf.Vec3d(*up)).GetInverse())
        for name, (op, _, _) in zip(self.optics, self.views[1:]):
            camera = base @ frames[name] @ np.diag([1,-1,-1,1])
            if name == self.optics[0]:
                camera[:3,:3] = camera[:3,:3] @ Rotation.from_euler("x", 65-self.head_pitch, degrees=True).as_matrix()
            op.Set(Gf.Matrix4d(camera.T.tolist()))
        for _ in range(warm):
            rep.orchestrator.step(rt_subframes=getattr(self,'subframes',2), delta_time=0, pause_timeline=False)
        images = [Image.fromarray(a.get_data()[:,:,:3].copy()) for _,_,a in self.views]
        self.head = images[1]
        images[1] = self.head.resize((448,280))
        main = images[0]
        draw = ImageDraw.Draw(main)
        for i, (image,label) in enumerate(zip(images[1:],self.labels)):
            if i > 0:
                image = image.transpose(Image.Transpose.ROTATE_180)
            y = 18 + i*323
            draw.rectangle((16,y,467,y+314),fill=(12,26,35))
            draw.text((27,y+1),label,font=self.font,fill='white')
            main.paste(image,(18,y+32))
        return np.asarray(main)
