低矮家具病房 / Low-furniture patient ward
========================================

当前版本按用户最新确认的尺寸修改：
  病床：地面至床垫上表面 36.0 cm（床单上表面约 36.8 cm），均低于 40 cm。
        床头/尾板不计入这项限高；保留成人床长、床宽和病人体型。
  左右床头柜：各 48.0 cm 高。靠输液架的柜面清空；呼叫器固定在床栏挂座，
        另一侧保留饮水瓶和水杯。
  输液架：含立杆、横杆和挂钩最高约 98.7 cm。
  独立药柜：约 98.0 cm 高、167 cm 长，内部两层，滑动玻璃门。
  对面药架：两层，最高约 96.2 cm。
  药盒：72 个，宽度为 2.4、2.6 或 2.8 cm，满足 2～3 cm 要求。
  药瓶：储药区 54 瓶，瓶体最大直径 4.4～4.6 cm；连同标签最大横向尺寸约
        4.94 cm，满足不超过 5 cm 的要求。另保留床头饮水瓶和悬挂输液瓶。

原版完整场景、纹理、脚本和视频备份在：
  versions/before_low_furniture/
  本次环境碰撞优化前版本：versions/before_environment_collision/

交付文件
  standard_patient_ward.usdc  —— 在 Isaac Sim 中 File > Open 打开。
  textures/                  —— USD 纹理，需与 usdc 保持相对位置。
  standard_patient_ward.blend —— Blender 源工程，含巡览相机动画。
  output/ward_walkthrough.mp4 —— 当前版本的 Isaac Sim 巡览视频。
  output/01_room.png ... 07_arms.png —— 当前版本的七个检查视角。
  output/isaacsim/            —— Isaac Sim 直接渲染的验证画面。
  output/geometry_audit.json  —— Blender 实际几何的尺寸、支撑、交叠及通道检查。
  output/usd_size_audit.json  —— 从交付 USD 的真实网格顶点独立复核尺寸。
  output/usd_validation.json —— USD 单位、碰撞归属、视觉一致性、相机及纹理依赖检查。
  output/requirements_audit.json —— 本次修改要求及证据。

布局
  室内约 6.4 × 6.8 米，米制，Z 向上。
  北侧低床，病人自然仰卧；双臂沿身体两侧、手掌朝下放在被面上，不收拢在胸前。
  枕头和被子重新适配，输液敷贴位于裸露前臂。
  病床两侧为矮床头柜；旁边低输液架的挂钩朝外，底座靠近床头柜；倒挂小输液瓶、滴斗、软管接至前臂。
  南墙为两层开放药架和加长的两层独立药柜，小包装药品分行摆放。
  保留洗手台、皂液器、擦手纸、脚踏垃圾桶、陪护椅、小桌、呼叫器、
  医用气体/电源面板、床头灯、时钟和收拢隐私帘。
  四脚带轮监护仪小桌已从床头柜/输液架右侧移至西侧墙边设备区，屏幕朝床位；
  不占用门口和陪护椅前方空间。监护仪为标示 DEMO 的示意界面。储药区药品可参与物理交互；不模拟临床输液流量。

物理交互配置
  床位标牌已由 B 01 改为 Medibot。
  按用户要求，输液架、柜门及抽屉均保持固定；没有开门/抽屉关节。
  72 个药盒、54 个药瓶为独立动态刚体，瓶肩、瓶盖和标签随同瓶体运动。
  柜体、层板、床头柜按部件建立固定碰撞，保留柜内空隙；弯曲挂钩为分段胶囊，保留开口。
  药盒采用盒体碰撞，药瓶采用平底凸包与肩颈盖的复合碰撞。
  摩擦系数：静摩擦 0.85 / 动摩擦 0.65；恢复系数 0。
  药盒质量暂设 30 g，药瓶 70 g 或 120 g，均为可调假设，需按真实物品标定。
  物理步长 1/240 s，TGS，CCD；碰撞接触偏移 0.5 mm，静止偏移 0。
  已通过 10 秒/2400 步 PhysX 静置检查、7 项空间碰撞查询，以及药盒/药瓶从
  台面上方 8 cm 落至床头柜的接触测试。测试姿态不写入交付场景，近侧柜面仍为空。
  地面、走廊、墙体、天花和门框使用固定实体碰撞，窗洞增加封闭碰撞面，入口保留。
  床栏、水龙头、输液架等曲线按曲率细分为胶囊碰撞，避免整块包围盒封堵空隙。
  洗手盆、座椅、床垫等保留精细静态网格；病人、被面、收拢帘布提供固定接触面，
  不模拟人体/织物变形。文字、液体、细软线缆和窗外光照背景不作为刚性障碍物。
  环境测试覆盖地面20cm网格、门口地面接缝1cm网格、墙面与窗缝密集射线检查，
  以及21个落地测试、1个跨地面接缝滚动测试、7个墙/窗/天花撞击测试、
  2个帘布双向撞击测试和1个门口通行测试。
  门口通行测试体直径60cm、总高160cm，检查几何通行余量，不代替实际机器人导航。
  output/environment_physics_validation.json：环境连续性、空隙及实际物理接触检查。
  上述验证覆盖物体接触及稳定性；尚未验证 Medibot 的完整抓取规划与控制。
  output/interaction_physics_manifest.json：物体路径、质量、碰撞体与视觉部件归属。
  output/interaction_physics_validation.json：实际 PhysX 稳定性、空间查询及落物测试。
  standard_patient_ward_visual.usdc：碰撞配置前的视觉副本，供重复生成碰撞使用。

重建（在本目录执行）
  blender -b --factory-startup --python scripts/build_ward.py -- --preview
  blender -b standard_patient_ward.blend --python scripts/audit_scene.py
  blender -b standard_patient_ward.blend --python scripts/export_collision_blueprint.py
  blender -b standard_patient_ward.blend --python scripts/export_usd.py
  /home/fsh/miniconda3/envs/g1dwaq/bin/python scripts/finish_usd.py
  OMNI_KIT_ACCEPT_EULA=YES /home/fsh/miniconda3/envs/g1dwaq/bin/python scripts/configure_interaction_physics.py
  /home/fsh/miniconda3/envs/g1dwaq/bin/python scripts/audit_interaction_usd.py
  OMNI_KIT_ACCEPT_EULA=YES /home/fsh/miniconda3/envs/g1dwaq/bin/python scripts/validate_interaction_physics.py
  OMNI_KIT_ACCEPT_EULA=YES /home/fsh/miniconda3/envs/g1dwaq/bin/python scripts/validate_environment_physics.py
  /home/fsh/miniconda3/envs/g1dwaq/bin/python scripts/audit_usd_sizes.py

注意：finish_usd.py 只在新导出视觉 USD 后执行；交互碰撞必须最后配置。

Isaac Sim 验证
  OMNI_KIT_ACCEPT_EULA=YES /home/fsh/miniconda3/envs/g1dwaq/bin/python scripts/verify_in_isaacsim.py

巡览视频
  blender -b standard_patient_ward.blend --python scripts/export_camera_path.py
  OMNI_KIT_ACCEPT_EULA=YES /home/fsh/miniconda3/envs/g1dwaq/bin/python scripts/render_isaacsim_video.py
  /home/fsh/miniconda3/envs/g1dwaq/bin/python scripts/encode_video.py
  /home/fsh/miniconda3/envs/g1dwaq/bin/python scripts/review_video.py

来源
  人物、陪护椅复用 NVIDIA Isaac Sim 官方资产。
  当前低床、矮床头柜、低输液架、低药架及独立药柜均按尺寸重新建模。
  assets/provenance.json 保留官方资产来源和使用状态；其余原始资产仍留在本机缓存中。
