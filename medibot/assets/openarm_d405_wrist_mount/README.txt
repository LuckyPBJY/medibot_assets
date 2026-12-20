OpenArm 官方 D405 腕部相机支架

来源：Enactic / OpenArm Hardware 1.1.0（OpenArm 01 / v1 附件）
官方仓库：https://github.com/enactic/openarm_hardware
官方发布：https://github.com/enactic/openarm_hardware/releases/tag/1.1.0
下载包：https://github.com/enactic/openarm_hardware/releases/download/1.1.0/openarm-hardware-1.1.0.tar.gz
原始目录：openarm-hardware-1.1.0/Attachments/
官方说明：https://github.com/enactic/openarm/discussions/328

文件
  wrist-camera_base.step：通用腕部安装底座，可编辑CAD。
  wrist-camera_base.stl：相同底座的网格，可用于打印/可视化。
  wrist-camera_D405.step：D405专用腕部支架，可编辑CAD。
  wrist-camera_D405.stl：相同支架的网格，可用于打印/可视化。
  LICENSE.txt：官方CERN-OHL-S-2.0许可证原文。
  download_manifest.json：来源、文件SHA256及网格检查结果。

原始文件未改动，保留官方CAD坐标和尺寸。
STEP明确采用毫米；对应STL亦按毫米使用。STL本身不编码单位。
在以米为单位的URDF/Isaac Sim中加载STL，需使用0.001缩放。
不要将STL数值直接当成米，也不要单独自动居中两个部件而破坏装配坐标。

STL包围盒尺寸（轴对齐，非安装孔距）：
  底座：168.11596 × 76.97117 × 26 mm。
  D405支架：45.1 × 74.63410 × 45.39305 mm。
两个STL均为闭合网格。这里下载的是支架和底座，不包含D405相机本体。
已安装到当前独立OpenArm和Medibot组合URDF的左右腕部。
现有hand.dae包含旧结构底板，安装时仅替换该视觉部件，保留滑轨与紧固件，避免重复底板。
安装位置按六孔螺栓圆及底板安装面确定；D405支架沿用官方底座坐标，四个连接孔逐一对齐。
六孔位置CAD数值误差小于0.001mm，四孔横向误差为0；这是模型对齐结果，不代表加工公差。
原手部惯量保留旧底板质量；新底座只增加材料增量质量，D405支架按1240kg/m³塑料密度估算。
每腕合计新增约18.2g（独立模型）/18.34g（组合标定模型），未包含真实相机及螺丝质量。
左右新增部件均为固定关节，跟随手掌运动；夹指mimic关系保持不变。
支架位于手掌局部+X侧，原始相机孔位/倾角未改。当前仅支架，无D405相机本体或传感器。
碰撞使用原手部主体+新增底座接口盒体+支架18个凸体；保留指夹活动空间。
验证与带新支架的视频见../../analysis/d405_mount/和../../analysis/robot_collision/videos/。
安装脚本：../../scripts/install_d405_wrist_mounts.py；derived/内为去旧底板的手部视觉和凸碰撞网格。
原始下载的四个STEP/STL文件未改动，SHA256仍与download_manifest.json一致。

版权：Enactic, Inc.；许可证CERN Open Hardware Licence Version 2 - Strongly Reciprocal。
对外分发或修改时请保留并遵循LICENSE.txt。

资产整理：derived/仅保留最终URDF引用的网格和材质。原始CAD/官方源文件保留；
旧未着色副本、未缩放碰撞副本和生成缓存已清理。重建时先运行对应安装/转换脚本，
再运行 match_robot_video_colors.py 恢复最终视频配色；历史派生文件路径不再代表当前目录内容。
