DJI Power 1000 V2 近似仿真模型（最终版）

按官方整体尺寸448×225×230 mm建立；不是官方CAD。
提手、接口、圆角等细节为近似，采用四AC输出接口布局。
官方尺寸来源：https://www.dji.com/uk/power-1000-v2/specs?set_region=GB

最终文件
  dji_power_1000_v2.usdc：Isaac Sim主资产，含材质、刚体和15个分部件碰撞体。
  dji_power_1000_v2.glb：通用材质模型，glTF标准Y向上。
  dji_power_1000_v2.urdf：单连杆物体，依赖meshes目录中的OBJ和MTL。
  meshes/：OBJ、MTL和STL最终网格。STL无颜色和物理属性。
  ../../analysis/dji_power_1000_v2/preview.png：最终外观预览。
  ../../analysis/dji_power_1000_v2/validation.json：合并后的尺寸、物理验证及最终文件哈希。

坐标和使用
  USD/URDF/OBJ/STL为米制、Z向上，X为长边，正面朝-Y，原点在底面中心。
  质量14.2kg采用官方净重；质心和惯量为均匀外包络估算。
  碰撞体保留提手开口；静摩擦0.75、动摩擦0.55、恢复系数0，启用CCD。
  USD主资产不含地面，可直接作为刚体载入自己的场景。
  已通过尺寸复核、5秒静置、8cm落物及提手空隙检查，并在Isaac Sim打开渲染。
  已通过固定关节安装到 ../urdf/medibot_ranger_openarm_scaled_075.urdf；
  插口面朝Ranger后方，距车尾8cm，下方为4mm铝质托板。
