最终模型资产

入口
  urdf/medibot_ranger_openarm_scaled_075.urdf：当前完整机器人。
  urdf/openarm_moveit_bimanual.urdf：独立双臂模型。
  medicine_basket/medicine_basket.usdc（或.urdf）：视频原篮体重建模型。
  dji_power_1000_v2/dji_power_1000_v2.usdc（或.urdf/.glb）：电源独立模型。

依赖目录
  openarm_description/：OpenArm网格、材质及许可证。
  ranger_mini_v3/：当前底盘网格、材质及官方原始模型。
  collision_optimized/：最终URDF使用的碰撞分块；不可当作缓存删除。
  openarm_d405_wrist_mount/：腕部相机支架及原始CAD。
  head_camera_mount/：头部支架、替换外壳及原始CAD。
  realsense/：官方相机模型、材质、来源和许可证。

目录仅保留最终可用格式、引用依赖及必要原始源文件。
预览、视频、对照图和验证报告统一在 ../analysis/ 对应部件目录。
提篮预览：../analysis/medicine_basket/reference_comparison.png
提篮视频：../analysis/medicine_basket/loading_test.mp4
资产整理记录：../analysis/asset_cleanup/cleanup_manifest.json
