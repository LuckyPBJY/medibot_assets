住院楼层场景 / Hospital Floor
============================

打开 hospital_floor.usdc。原 standard_patient_ward.usdc 保留不变。
本场景通过项目内相对引用复用原病房资源；迁移时请保留整个 medibot/ward 目录。

布局
  四间病房位于共享走廊两侧，每侧两间；药房位于走廊东端。
  病房维持原室内约6.4×6.8m，保留病床、病人、床头柜、输液架、监护仪、
  洗手设施、陪护椅/桌、呼叫器、医用气体/电源面板、阅读灯及隐私帘。
  病房内已移除独立药柜、开放药架及库存药品，饮水用品和输液用品保留。
  走廊墙间宽2.4m，墙面保护条处的实际净宽约2.345m。
  病房入口净宽1.3m，药房入口1.6m；病房门固定在室内侧开位。
  药房四组开放低药柜、洗手设施及32件独立动态药品，共16盒、16瓶。
  每柜8件药品，药盒与药瓶交替混排在前侧单排，相邻药品外边缘净距15cm。
  药品朝向取药通道，减少机械臂向柜内探入的距离。原单间病房的126件库存仍保留在原文件中。
  楼层为单层室内场景，走廊西端为封闭墙；未增加楼梯、电梯或其他房间。

统一尺寸
  床垫上表面36.0cm，床单上表面约36.8cm，均低于40cm。
  床头柜48.0cm；输液架含挂钩约98.7cm；药柜最高98.0cm。
  每组放药台面的上表面为50.0cm。初始药品底面设50.06cm，启用物理后自然落稳。
  药瓶最大横向尺寸不超过5cm，药盒宽度保持2～3cm。
  靠近输液架的床头柜台面为空；病人手臂保持沿身体两侧、放在被子上。

外观多样性
  01：青绿色被子、浅蓝病号服、自然肤色、桦木色床边家具、白色杯具。
  02：蓝色被子、淡紫病号服、偏暖肤色、较宽面部轮廓、深胡桃木色、蓝色杯具。
  03：梅紫色被子、米色病号服、较浅肤色、较窄面部轮廓、灰木色、陶土色杯具。
  04：鼠尾草绿被子、浅绿病号服、较深肤色、独立面部轮廓、枫木色、绿色杯具。
  床单/枕套与陪护椅也采用对应的细微色彩变化。
  患者基于原成人模型做肤色、衣着和头部轮廓变化；身体、手臂、手的位置未改。
  头部变形仅在毫米尺度，视觉与静态碰撞使用同一网格；不模拟人体软组织。

配置与重建
  scripts/build_hospital_floor.py：布局、药柜、物理材质及药品摆放。
  scripts/hospital_floor_appearance.py：四间病房的病人、床品与用品外观组合。
  floor_output/layout.json：实际生成的布局、物品路径及外观参数。

  /home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/ward/scripts/build_hospital_floor.py
  /home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/ward/scripts/audit_hospital_floor.py
  /home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/ward/scripts/audit_pharmacy_reach.py
  /home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/ward/scripts/validate_hospital_floor_physics.py
  /home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/ward/scripts/render_hospital_floor.py
  /home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/ward/scripts/prepare_hospital_floor_delivery.py --comparisons-only

当前机器人程序加载
  /home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/sim2real/scripts/launch_lowlevel.py --scene floor

支持原 launch_pico.py 的 --scene floor 选项，默认值仍保持原病房。
本次自动检查没有启用Pico或真实CAN设备；各自动测试结束后会退出。

证据与范围
  floor_output/geometry_audit.json：四间病房设施、尺寸、外观差异、药柜与药品、
    前排混摆与15cm净间距、
    材质引用完整性，以及单一连续地面实体检查。
  floor_output/physics_validation.json：PhysX地面密集射线、落地/滚动、墙体和天花碰撞、
    五个入口的保守机器人包络通行、走廊/停靠位包络检查，以及32件药品静置稳定性。
  floor_output/reach_validation.json：当前URDF双臂对32件药品的名义抓取高度IK，共64个目标。
    这是运动学可达性检查，不代表已完成避碰轨迹规划或实际药房抓取。
  floor_output/robot_runtime_validation.json：当前机器人在最终楼层内的真实ROS/PhysX
    短距离底盘运动、双臂/夹爪响应、关联约束和停车检查；不是自主导航试验。
  floor_output/validation.json：最终场景、检查报告、代码和视频的校验值。

展示
  floor_output/topdown.png、overview.png：楼层俯视和整体视图。
  floor_output/ward_01.png～ward_04.png：四间病房。
  floor_output/ward_01_patient.png～ward_04_patient.png：病人近景。
  floor_output/room_variants.png、patient_variants.png：四间房/四位病人的并排对比。
  floor_output/pharmacy.png、pharmacy_aisle.png、pharmacy_surface.png：药房与50cm药面。
  floor_output/floor_walkthrough.mp4：楼层巡览。
  floor_output/robot_runtime.mp4：当前机器人在楼层内的控制检查录像。
  展示时仅在会话层隐藏天花板，实际交付场景保留完整天花和碰撞。

输液瓶与一体吊环
  药房16只瓶均引用 assets/infusion_bottle/infusion_bottle.usdc；瓶身和尾部吊环为
  布尔合并的单一闭合连通网格，整瓶只有一个刚体。瓶身最大宽46mm，轻微平底避免横放滚动。
  吊环外径44mm、内径34mm，现有挂钩管径12mm；环孔采用32段胶囊碰撞，保留真实开口。
  横放瓶口朝过道，瓶口突出台面前沿20mm，瓶身完整支撑；混排横向净间距仍15cm。
  瓶口 HeadGraspFrame 与吊环 RingFrame 随瓶移动；质量120g为仿真假定值。
  physics_validation.json 检查所有药品静置，reach_validation.json 检查瓶口处名义IK。
  infusion_hanging_validation.json / infusion_hanging.mp4 / infusion_hanging.png：
  会话中把同一瓶模型放到现有空挂钩上，以重力和碰撞自由模拟8秒；没有固定关节或吸附。
  这验证被动悬挂稳定性，尚未执行机器人穿环挂瓶或抓取轨迹。
  infusion_bottle.png：横放瓶近景；pharmacy_surface.png：药盒与输液瓶混排。

正在输液的吊瓶与药盒摆放更新
  四间病房的 ActiveInfusionBottle 与药房使用同一 infusion_bottle.usdc 资产，
  原有小吊瓶/吊环停用；滴斗、穿刺器、输液管上段重新对齐，病人端保持原位。
  每瓶独立一个动态刚体，靠现有挂钩接触悬挂；没有吸附、固定关节。
  infusion_hanging_validation.json 现在检查四个实际使用中的吊瓶，记录初始和最终
  吊环/挂钩胶囊表面的间隙；录像展示实际输液吊瓶。
  药房16个药盒绕宽度方向旋转90度，以长面躺放；长轴沿台面前后方向，宽度保持2～3cm。
  所有药品仍单排交替摆放、横向净间距15cm、台面高度50cm。
