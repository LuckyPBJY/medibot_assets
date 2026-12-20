用户提供的头部外壳与相机支架（155°装配）

安装入口：../urdf/medibot_ranger_openarm_scaled_075.urdf
仅修改组合URDF；独立openarm_moveit_bimanual.urdf保持原样。

原始模型（保持字节不变）
  openarm_body_thickened.stl：替换顶部后半壳，原半壳X=-84.75..0.25、Y=-80..80、Z=613..773mm。
  bracket_main.stl：主支架，原坐标Z=778..1165mm，自身高387mm。
  bracket_camera_seat.stl：相机座，按源设计铰链位置锁定为155°。
  原始来源：/media/fsh/Hao Zhao 赵豪/Music/openarm_standalone/final/

URDF对应连杆
  openarm_body_link0：立柱、底座、另一半头部外壳及原有其余视觉部件，保留原惯量/碰撞组合。
  openarm_head_thickened_shell：加厚半壳，固定到openarm_body_link0。
  openarm_head_camera_bracket：主支架，固定到openarm_body_link0。
  openarm_head_camera_seat：相机座，固定到主支架；rpy=(155°,0°,90°)。
  这里155°是原生成器SEAT_TILT的角度约定，不是相机光轴相对地面的角度。

几何与孔位
  源文件单位毫米，按组合模型现有0.00100258732212单位比例安装，保持与原OpenArm标定一致。
  半壳与原头部CAD共用坐标，不另行平移或居中；只移除原30528三角面的对应半壳。
  主支架底板4孔中心与加厚壳4孔中心匹配。沿Z下移约0.109985mm，贴合实际壳顶777.890015mm。
  相机座变换依据源目录tools/bracket_generator.py铰链链条，修改倾角为用户指定155°。
  四孔中心误差<0.001mm，铰链孔与主支架铰链轴的横向误差<0.001mm。
  原模型24齿/15°齿距。155°非整档；源STL齿尖存在约0.009374mm³微小交叠，48处小碎片的最薄外廓约0.035mm。
  不修改用户原STL，不把微小齿尖交叠称为零干涉；实物定位齿锁紧仍需确认。此点不影响固定组件在当前仿真中的运行。

外观与碰撞
  derived/body_retained.obj移除且仅移除对应旧半壳，保留其余128545三角面及配色。
  derived/thickened_shell.obj、bracket_main.obj、camera_seat.obj与原STL几何等价，用OBJ/MTL保留白色塑料和深色相机座材质。
  原身部20凸体保留，新增加厚半壳22凸体、主支架20碰撞体、相机座3盒体，共45个新增碰撞体。
  主支架工字柱采用三段实心截面盒体，保留两侧凹槽；相机座保留两耳之间空隙。
  小螺丝孔/定位齿在简化碰撞中不建可插入孔；实际孔位证明使用原STL，不使用简化碰撞网格。
  原手臂、夹指mimic、Ranger、电源及两套D405腕部支架保留，旧关节定义不变。
  新部件均为固定关节，不增加独立运动自由度；当前不含头部相机本体/传感器。

质量
  按塑料密度1240kg/m³估算。原body惯量已包含旧半壳，只计入新旧半壳的质量和质量矩增量，避免重复质量。
  主支架及相机座按完整几何计算质量/质心/惯量。实际材质、填充率、相机和螺钉质量需按实物修订。
  加装后整机视觉最高点约1.49435m，双臂原有位置和尺寸不变。

验证与视频
  ../../analysis/head_camera_mount/：孔位、几何交叠、结构、整机及头部近景。
  ../../analysis/robot_collision/motion_grasp_validation.json：安装后的自碰撞、14关节运动及原病房药品夹取/释放复测。
  ../../analysis/robot_collision/videos/：四个更新后的验证视频。

重建：scripts/install_head_camera_mount.py（运行需coacd、pycollada、trimesh等生成依赖）。
模型运行只需要当前项目中的URDF和资产，不依赖外部盘或生成工具。
生成脚本优先读取原始来源；外部盘不在时可直接使用本目录已复制的三个STL。
重建OpenArm组件/重新定位其根部后，先恢复腕部支架，再最后运行头部安装脚本并重新验证。

资产整理：derived/仅保留最终URDF引用的网格和材质。原始CAD/官方源文件保留；
旧未着色副本、未缩放碰撞副本和生成缓存已清理。重建时先运行对应安装/转换脚本，
再运行 match_robot_video_colors.py 恢复最终视频配色；历史派生文件路径不再代表当前目录内容。
