当前URDF入口（2026-11-07）

medibot_ranger_openarm_scaled_075.urdf
  当前Ranger+MoveIt/v10双臂+DJI电源+腕部支架+155°头部支架+3台RealSense相机。
  80个连杆、79个关节，14个双臂旋转关节、4个夹指平移关节、8个底盘轮/转向关节。
  文件名scaled_075为历史名称，不代表当前统一0.75倍缩放。
  Ranger地面至滑轨32.5cm；原OpenArm自身77.5cm，根部距车头15cm。
  头部支架加装后，当前整机外观高度约149.435cm；双臂原有安装位置和尺寸不变。
  电源接口面朝车尾，距车尾8cm，下面使用4mm托板。

openarm_moveit_bimanual.urdf
  独立OpenArm模型，31个连杆、30个关节；保留world和空base_link兼容分支。
  用户指定的MoveIt/v10来源，另装左右官方D405腕部底座/支架；不含组合模型专用头部支架和相机本体。
  模型自身保持原始尺寸。组合模型按77.5cm约1.00259倍标定。

部件
  两个URDF均包含左右finger_joint2跟随同侧finger_joint1的mimic，倍率1、偏移0。
  两根夹指的移动轴方向相反，所以同向行程对应对称开合；只控制同侧finger_joint1。
  组合中的头部后半壳已替换为用户openarm_body_thickened.stl，另一半头壳、立柱和基座保留。
  主支架与相机座按孔位固定，SEAT_TILT=155°。原定位齿有极小交叠，见头部安装说明。
  D405两台安装在腕部支架，D435i一台安装在头部155°相机座。
  相机采用RealSense官方模型：D405独立STL；D435i按官方Xacro复用d435.dae外壳并包含IMU坐标系。
  相机保持官方原尺寸，支架孔距微差在M3孔余量内；全部网格、材质及许可证均保存在本项目。
  已加入外观、碰撞、名义质量及光学/IMU名义坐标系；图像和深度输出尚未配置。

物理
  当前组合438个显式凸体/盒状碰撞体，包含原电源和托板盒体。
  手指按视觉几何生成，增加4个贴近指尖的平面接触盒，不使用吸附或物体固定绑定。
  Isaac导入：parse_mimic=True，merge_fixed_joints=True，convex_decomp=False，物理步长1/240秒。
  导入后、World.reset之前调用scripts/robot_interaction_physics.py中的configure。
  指夹force驱动、最大10N，mimic频率2000、阻尼比1，求解位置/速度迭代64/16，接触偏移0.5mm。
  PhysX参数不能由标准URDF完整表达，默认导入不会自动获得全部运行设置。
  启用自碰撞的14关节运动及两侧病房药盒/药瓶夹持提起约7cm、保持2秒、放回支撑面后开爪复测通过。
  测试固定底座、采用准备好的抓取位置，不代表完整病房自主取药或全工作空间规划。
  原v20 ros2_control配置已移除；用户提供的MoveIt源不含SRDF、规划器或正式控制器联调配置。

说明与证据
  ../../analysis/robot_collision/README.txt、motion_grasp_validation.json：当前运动/抓取与视频校验。
  ../../analysis/robot_collision/videos/：21秒逐轴运动、12秒夹持放回视频，各两组。
  ../../analysis/realsense_installation/：相机孔位、间隙、名义外参和预览。
  ../../analysis/head_camera_mount/：头部替换、孔位、155°定位齿微小交叠及预览。
  ../../analysis/d405_mount/：腕部支架替换、孔位与夹指间隙。
  ../../analysis/power_mount/、openarm_replacement/、materials/：安装、来源、独立性和配色的历史验证。
  历史报告保留生成时哈希；当前URDF证据以robot_collision及realsense_installation目录为准。

重建顺序
  scripts/update_openarm_component.py：从本地独立URDF更新双臂，清理旧相机分支避免悬空引用。
  scripts/apply_robot_colors.py、scripts/optimize_robot_collisions.py：配色与碰撞。
  scripts/install_d405_wrist_mounts.py：左右腕部支架与底板替换。
  scripts/install_head_camera_mount.py：组合专用后半壳/155°支架。
  scripts/install_realsense_cameras.py：最后恢复3台官方相机、原尺寸和名义坐标系。
  然后重新运行相应几何/运动/视频验证。生成工具依赖与来源见各assets目录README。
