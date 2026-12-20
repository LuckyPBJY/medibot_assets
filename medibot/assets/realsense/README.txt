RealSense D405 / D435i 官方模型与安装

来源：RealSenseAI 官方realsense-ros仓库，Apache-2.0（LICENSE）。
固定提交：7a87097c499e3b0b69518d54a8e7a9ac1924e87c。
https://github.com/realsenseai/realsense-ros/tree/7a87097c499e3b0b69518d54a8e7a9ac1924e87c/realsense2_description
来源、下载文件SHA256、数据手册及Isaac资产检索链接见SOURCE.json。
在所查Isaac Sim公开资产目录未找到D405/D435i型号，本次采用相机厂商官方ROS模型，非D455替代模型。

已安装到 ../urdf/medibot_ranger_openarm_scaled_075.urdf
  左腕：realsense_left_d405_housing，固定到openarm_left_d405_mount_bracket。
  右腕：realsense_right_d405_housing，固定到openarm_right_d405_mount_bracket。
  头部：realsense_head_d435i_housing，固定到openarm_head_camera_seat；相机座仍为155°。
  相机视线：D405朝向夹指工作区；D435i朝前下方。与原支架的装配方向一致。
  独立OpenArm URDF不作修改。

模型
  meshes/d405.stl：官方原件，毫米单位，名义42×42×23mm。
  meshes/d435.dae：官方原件，米单位，名义90×25×25.05mm；无外部纹理依赖。
    官方_d435i.urdf.xacro本来就调用D435外壳，并增加D435i IMU坐标系；并不存在本次漏下D435i专用网格。
  derived/d405_colored.obj / .mtl：保持全部3892三角面，仅加入铝灰/镜头黑材质分区。
  D435官方CAD本身为统一灰色材质，未伪造厂家彩色纹理。
  upstream/：相关原始Xacro供来源和名义外参核对，不是完整的可直接安装ROS包。
  最终URDF已展开全部所需定义，运行时不需要ROS包、网络或外部盘。

尺寸与孔位
  相机保持官方名义尺寸，不随OpenArm额外缩放。
  现有支架按OpenArm标定放大约0.2587%，因此D405的20mm后部M3孔距每侧差约0.02587mm，D435i的45mm后部孔距每侧差约0.05821mm。
  相机后背与安装面贴合、孔轴同向，两者偏差均在M3通孔的径向余量内；未靠拉伸相机强行对孔。
  D405使用后部两颗M3孔，不是底部三脚架孔。后背装入腕部支架2mm厚背板的内侧。
  D435i使用后部45mm孔距的两颗M3孔，后背安装到相机座4mm板面。
  D405与腕部支架的原始CAD布尔交叠约0.00001245mm³，为贴合面数值量级。

物理与坐标系
  三个外壳均有盒状碰撞。名义质量D405各60g，D435i为75g，按数据手册选取。
  惯量按均匀盒体估算；未使用官方Xacro明确标注“不可靠”的占位惯量。
  增加官方名义camera_link、depth/IR/color帧和optical帧，以及D435i的accel/gyro帧。
  坐标系按官方名义外参建立，不是实机标定结果。
  本次只有模型/物理/坐标系，没有在USD内创建图像/深度传感器或配置ROS图像发布；不声称已经可以采集数据。

验证
  ../../analysis/realsense_installation/geometry_validation.json：孔位、名义外参和不使用相邻过滤的相机/夹指检查。
  相机与活动夹指的最小检查间隙约30.13mm（25个开口位置）。
  d405_cad_fit.json：对原始相机STL与支架STL做Manifold布尔检查。
  urdf_validation.json：80连杆、79关节、两组原夹爪mimic保持；所有资源均在项目内。
  ../../analysis/robot_collision/motion_grasp_validation.json：加装后的14关节运动、两侧药盒/药瓶提起约7cm、保持2秒、物理放回支撑面后开爪通过。
  四个运动/抓取视频已更新到包含三台相机的版本。此测试固定机器人底座，不代表全工作空间或导航验证。

重建
  python scripts/install_realsense_cameras.py（使用项目中已下载模型，不联网）。
  若重建OpenArm及支架，顺序：OpenArm组件 → 配色/碰撞 → D405腕部支架 → 头部155°支架 → 本相机安装脚本 → 验证。
  最终安装入口为组合URDF；不应把原始STL的毫米坐标直接当成米。
