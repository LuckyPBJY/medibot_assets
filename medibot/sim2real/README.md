# Medibot 底层仿真与真机接口

基准为真机工程 `main@ab9c7b67c577ecfac2c182d27a181b0110514dee`。
实现范围：OpenArm 双臂位置/轨迹控制、物理夹爪、自由 Ranger 底盘、轮组里程计和 TF。
不启动策略推理、真实 CAN 或真实相机驱动。

## 当前工作状态

按main重新对齐后，25项单元检查和6组ROS/PhysX验收全部通过：14关节响应、
轨迹执行与取消、夹爪关联、底盘前进/自转/横移、轮组里程计、双臂与底盘协同、TF、
暂停/恢复、软件停止、反馈丢失停用控制器、墙面阻挡及药品物理抓放。
药盒和药瓶分别夹起7.07cm、7.14cm，停止期间保持，随后放回并松爪；没有吸附或物体绑定。
完整控制验收证据及46份源码文件、调色前URDF和3段运动视频的校验值见`../analysis/sim2real/validation.json`。
18份参考源码已与本地main及其固定Ranger子模块核对，记录见`generated/main_source_verification.json`。
后续根据实机视频仅调整了外观材质；非外观URDF结构与验收版本一致，核对见
`../analysis/materials/video_color_match/color_match.json`。外观环视见同目录`robot_color_orbit.mp4`。
测试进程已退出，Pico遥操作保持关闭。
这些结果证明本机仿真闭环可运行；真机动力学标定和真机迁移试验尚待完成。

## 目录

- `reference/main/`：固定提交的控制配置与参考源码，保留原许可头。
- `config/robot.json`：物理步长、关节驱动、限速、看门狗、底盘与坐标参数。
- `src/medibot_lowlevel/`：按名称绑定的模型、四轮运动学、实际轮组里程计和 PhysX 后端。
- `ros_ws/src/medibot_isaac_hardware/`：Humble `ros2_control SystemInterface`。
- `generated/`：从实际物理 URDF 生成的 ROS 描述与控制器配置。
- `scripts/`：独立环境安装、构建和启动入口。

## 环境与启动

本机 Isaac Sim 使用 Python 3.11。外部控制器使用独立 Ubuntu 22.04 / ROS 2 Humble
用户目录环境，不向主机 Ubuntu 24.04 安装 Humble，也不改动真机源码工作区。
环境默认位于 `~/.local/share/medibot/ros_humble`，可用 `MEDIBOT_ROS_STORE` 修改。
安装阶段使用固定版本 PRoot；控制器运行在独立的非特权 user/mount/PID namespace 中，
直接运行本机 CPU 指令，不让 ptrace 介入多线程控制循环。需要系统允许 `unshare` 用户命名空间。
网络仍为主机网络，工作区只映射到该命名空间中的 `/workspace`。

```bash
cd /home/fsh/zhaohao/medibot_isaacsim
/home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/sim2real/scripts/bootstrap_humble.py
/home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/sim2real/scripts/launch_lowlevel.py --build
```

Isaac Python 路径可通过 `MEDIBOT_ISAAC_PYTHON` 覆盖。默认 ROS domain 为 42，两端必须一致。
使用单独的 UDP DDS 配置，避免不同根目录环境的共享内存锁冲突。

`--mode trajectory` 选择轨迹控制器；默认 `forward`。
`--gui` 显示界面；`--scene ward --x ... --y ...` 使用病房及指定出生位置。
`--video /absolute/path/review.mp4` 录制真实物理过程。
配置变更后重新生成描述、停止并重启整个启动程序，即为可重复的整机重置入口。

## 控制与反馈约定

- 双臂使用 main 原命令话题及 ros2_control 控制器，位置单位 rad。
- 夹爪复用 main 独立 `gripper_cmd_node`，command/issued 单位为单指行程 m；
  不能将该值直接解释成两指间净开口。夹持依靠接触与摩擦，未绑定物体。
- `/joint_states` 由仿真单一发布者发送全部 26 个可动关节的实际状态；
  ros2_control 的 16 关节 broadcaster 使用局部话题。
- 控制器管理器向 `/medibot/sim/joint_commands` 发 16 个独立双臂/夹爪位置目标。
- `/cmd_vel` 接收车体 vx、vy、wz。默认复现 main 的模式选择：有 vy 时使用平行模式并忽略 wz；
  小半径转弯选择原地旋转并忽略 vx；其余为双阿克曼。不会暗中变成任意全向联合速度。
- 轮组控制与里程计使用main驱动的494 mm轴距、364 mm标称轮距；CAD物理轮距370 mm保留。
  两者差异有意保留在报告中，待真机尺寸与里程计试验确认，不擅自改写机械模型。
- `/odom` 从实际轮速、实际转向角拟合并积分，不积分命令、不使用精确位姿作弊。
- `/medibot/ground_truth/odom` 独立给出物理真值，只用于误差评估。
- TF：`sim_world → world → odom → base_link → OpenArm/TCP`。
  `world/odom` 高度原点在初始底盘根部高度，匹配平面真机驱动的 base_link.z=0 约定；
  `sim_world` 保留地面坐标。ground truth 使用独立 child，避免给 base_link 两个父节点。
- 当前不提供真实电机力矩反馈；JointState.effort 留空，适配插件对应状态为 NaN。

## 停止、暂停与校准边界

- 底盘命令超时后发送零轮速目标；实际停车仍受惯性、摩擦与驱动力限制。
- 双臂硬件命令超时或软件停止时，手臂改为保持当时的实测姿态，防止继续追赶未完成目标；
  夹爪保留原夹持目标与预紧力，不将受载手指的实际位置当作新的松开目标。
- 物理反馈超时由硬件接口拒绝继续发命令，独立看门狗停用活动的双臂/夹爪控制器。
  反馈恢复不会自动重新激活控制器。可重启底层栈，或在窗口中显式点击“恢复控制”；
  恢复程序要求反馈持续健康，先按实测姿态重置IK，再激活控制器，并要求松开握把后重新接手。
- `/medibot/sim/pause`、`/medibot/sim/emergency_stop` 使用 `std_srvs/SetBool`。
  暂停保持仿真时间；恢复后底盘需要新命令。急停为仿真软件功能，不代表真机安全认证。
- 双臂采用 main 中前7个电机的力驱动起始增益，而非旧演示的极高刚度加速度驱动。
  这不意味着已完成电机辨识；测量曲线才是校准依据。
- 手指驱动按main的线性映射转换旋转电机增益；333N是main手指URDF的effort字段，不代表实测夹持力。
  轮驱动20Nm、质量分配和惯量仍是仿真估计；转向5Nm来自示例且曾出现静止承载转向受阻。
- 当前只向外导出双臂位置命令接口；velocity/effort 控制器不支持激活。
  forward 与 trajectory 控制器必须通过资源管理切换，不能同时驱动同一关节。

## 单元检查

```bash
PYTHONPATH=medibot/sim2real/src /home/fsh/miniconda3/envs/g1dwaq/bin/python \
  -m unittest discover -s medibot/sim2real/tests -v
```

数学测试验证几何和边界，不能代替 ROS/PhysX 的实际运动、抓取、停车及里程计验收。

## ROS 操作示例

另开终端，以同一个 `ROS_DOMAIN_ID` 执行以下命令。默认域为42。

```bash
# 查看实际控制器状态。
/home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/sim2real/scripts/humble_exec.py -- \
  ros2 control list_controllers

# 底盘低速前进；Ctrl+C停止心跳，后端超时停车。
/home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/sim2real/scripts/humble_exec.py -- \
  ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.05}, angular: {z: 0.0}}'

# 夹爪沿用main的command→独立节点→Action链路。
/home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/sim2real/scripts/humble_exec.py -- \
  ros2 topic pub -r 10 /gripper/left/command std_msgs/msg/Float32 '{data: 0.03}'

# 仿真软件急停；data:false解除。不是物理安全认证功能。
/home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/sim2real/scripts/humble_exec.py -- \
  ros2 service call /medibot/sim/emergency_stop std_srvs/srv/SetBool '{data: true}'
```

双臂forward控制停止发布后保持最后目标，与main控制器语义一致。
forward与trajectory控制器通过controller_manager切换；默认不会同时激活。

## 与main的参数对齐

`sync_main_parameters.py`读取经过SHA256校验的main源码快照，生成`config/robot.json`和
`generated/main_parameter_alignment.json`。重新同步：

```bash
/home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/sim2real/scripts/sync_main_parameters.py
/home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/sim2real/scripts/humble_exec.py -- \
  python3 /workspace/medibot/sim2real/scripts/generate_control_description.py
```

| 项目 | main一致的设置 |
|---|---|
| 双臂Kp | 20,20,20,20,5,5,5 |
| 双臂Kd | 2.75,2.5,0.7,0.4,0.7,0.6,0.5 |
| 遥操作关节速度 / 准备姿态时长 | 3rad/s / 2个仿真秒 |
| XR发布 / IK / 控制器 / 里程计频率 | 60 / 50 / 100 / 50Hz |
| 位移缩放 / 握把激活与释放 / 滤波 / 缓入 | 1.0 / 0.9与0.55 / 0.5 / 0.2s |
| 摇杆线速度 / 角速度 / 死区 | 0.1m/s / 0.2rad/s / 0.1 |
| 底盘驱动速度参数 | 1.5m/s / 4.8rad/s；不是摇杆速度 |
| 驱动轴距 / 轮距 / 最小半径 | 0.494m / 0.364m / 0.47644m |
| 夹爪旋转电机Kp / Kd | 5 / 0.1 |
| 夹爪行程与电机角度 | 0～0.044m；电机0～−1.0472rad |

夹爪转换使用α=1.0472/0.044=23.8rad/m；依照虚功关系，直线关节
Kp=5α²=2832.2N/m，Kd=0.1α²=56.644N·s/m。不是将电机旋转增益直接填入直线驱动。
main的这段行程映射本身带有近似假设，仍需真实机构标定。
两侧22个臂体/手掌/夹指的质量、质心和惯量已恢复为main原值，不再随几何缩放；
四个夹指关节限制恢复为0～0.044m、10m/s、333N（源URDF限制，不代表实测夹持力）。
关联夹指采用刚性mimic约束。恢复脚本为`sync_main_inertials.py`，报告在
`generated/main_inertial_alignment.json`，安装几何、关节轴、外观与碰撞形状不变。

控制器YAML保留main原有参数，不再额外放宽轨迹容差，也不另设夹爪goal_tolerance/max_effort/allow_stalling。
原先额外添加的双臂加速度斜坡、底盘加速度斜坡、0.6rad/s转向限制与轮向门控已移除；
仿真硬件位置目标直通，与main的hardware write一致；3rad/s限制只由main的IK遥操作算法施加，
不在仿真后端重复限速。
转向运动仍受物理URDF关节限速和驱动力限制。
main未公开的底盘固件电机增益、实际驱动力、摩擦及动态响应仍是待辨识项，不能宣称已经与实机一致。

## 底盘缺失参数的参考与范围

按用户确认，真机固件未公开的底盘驱动增益采用功能等效方案。参考
[AgileX官方Ranger四轮转向仿真](https://github.com/agilexrobotics/ugv_gazebo_sim/tree/9d7888affce35321c657c1c8528307f3115b9d41/ranger/four_ws_control)
的四个转向位置接口、四个驱动速度接口，以及
[ROS2转向控制器文档](https://control.ros.org/humble/doc/ros2_controllers/steering_controllers_library/doc/userdoc.html)
的反馈里程计和命令超时机制。参考源码及校验值保存在`reference/upstream/ranger_gazebo/`。
该示例含旧Mini V2几何，当前仍保留项目Mini V3模型和main驱动尺寸，不照搬旧车型质量或轮距。
验收覆盖前进、自转、横移、里程计、超时停车、墙面碰撞及双臂/夹爪同步操作。

## VR底盘的心跳适配

main的`rbm_base_control`只在摇杆数值变化时发布速度，与超时停车不兼容。
提供`vr_base_heartbeat.py`，保留左Y前进、右X反向转弯、0.1死区和0.1m/s、0.2rad/s限速，
固定20Hz发布，并在VR输入丢失0.3s后发送零速度。仿真和真机ROS环境都可复用该逻辑。
使用它替换原`base_controller`，不要同时启动两个底盘命令源。

```bash
/home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/sim2real/scripts/humble_exec.py -- \
  python3 /workspace/medibot/sim2real/scripts/vr_base_heartbeat.py --ros-args -p use_sim_time:=true
```

该节点默认不随底层启动，因为没有VR输入时无需启动遥操作程序。它不打开CAN设备。

## 完整验收与证据

```bash
/home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/sim2real/scripts/run_validation.py
/home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/sim2real/scripts/plot_validation.py
```

验收依次在病房执行14关节响应、夹爪开合、控制器资源互斥、轨迹执行与取消、底盘运动、
轮组里程计、双臂与底盘同时运动、TF、暂停/恢复、急停，并单独从靠墙的初始位置检查持续速度命令下的墙面阻挡。
还通过关闭正常反馈验证控制器停用和未执行目标被丢弃。反馈故障服务与诊断状态仅在
`--test-faults` 下启用，正常启动不提供故障注入入口。
最后用病房原始30g药盒和120g药瓶测试物理夹起、软件停止期间保持与放回。

抓取测试使用安装在底盘上的临时测试垫，药盒按指垫中心确定高度，药瓶垫高20mm，
为瓶盖和手掌横梁保留间隙，避开滑轨保守凸碰撞体。
碰撞导入后解除碰撞组实例化，确保386个形状的接触参数实际生效；视觉网格保持实例化。
四个16×18mm指垫采用PhysX扭转摩擦接触半径8mm、最小3mm，模拟有限橡胶接触面。
这些接触与摩擦值是仿真近似，需实物标定，未改变main电机增益。
药品仍是独立动态刚体；不增加物体固定关节、吸附、关闭重力或运动中改写物体位姿。
放置测试按瓶底与支撑面的间隙停止下降，再逐步松爪，避免将瓶体压入台面。
该测试使用仿真真值判断间隙，不代表已实现真实视觉/力觉放置。
测试垫仅在`--grasp-fixtures`下创建，不写入机器人URDF；这不是自主从药柜取药的证明。

证据保存在`../analysis/sim2real/`：

- `validation.json`：新报告检查、源码/URDF校验值、视频逐帧解码清单。
- `motion_validation.json`、`base_validation.json`、`coordination_validation.json`、`frames_safety_validation.json`、`wall_validation.json`、`grasp_validation.json`。
- `*_trace.csv`：仿真时间、阶段、实际关节位置/速度、实际下发目标、物理真值与轮组里程计。
- `arm_tracking.png`、`base_odometry_and_wheels.png`：供复核的曲线。
- `ward_lowlevel.mp4`、`ward_wall_contact.mp4`、`physical_grasp.mp4`：真实物理步进录制。

未启用相机RGB/深度发布，也未接入π0.5；相机模型与TF保留。
后续真机迁移必须辨识关节零位/工具坐标、夹爪行程映射、驱动响应、轮胎有效半径与摩擦，
并核对364/370mm轮距差异。当前驱动起始值和示例力矩不能当成已完成的真机标定。

## Pico 遥操作

统一入口同时启动 Isaac 病房仿真、底层控制器、XR→ROS 桥接、main 的 Placo IK 适配、
夹爪命令节点与底盘心跳。复用已运行的 XRoboToolkit PC Service；未运行时自动启动本机安装的服务。
主机 SDK 使用 `xrteleop` Python 3.12，ROS/Placo 使用独立 Humble Python 3.10，
两者通过仅绑定127.0.0.1的UDP数据包连接。不会启动真机CAN驱动。

```bash
cd /home/fsh/zhaohao/medibot_isaacsim
/home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/sim2real/scripts/launch_pico.py
```

默认加载病房并显示独立实时画面窗口；物理引擎与窗口分进程，避免桌面锁屏/窗口停顿阻塞关节反馈。
画面来自Isaac真实渲染的相机，不是动画回放；窗口下方显示Pico连接状态和操作提示。
`--headless` 用于无窗口检查，`--scene empty` 用于空场景。
`--video /absolute/path/pico.mp4` 录制过程。Ctrl+C停止此次启动的组件；已有PC Service继续运行。
不要另外启动 `launch_lowlevel.py`、真机的VR启动脚本或旧底盘遥操作节点。
SDK Python可通过`--sdk-python`指定。新环境先运行`bootstrap_humble.py`、`launch_lowlevel.py --build`，
停止底层后运行`bootstrap_pico.py`安装Placo；当前机器已安装。

Pico与电脑在同一可互通的网络中，打开头显上的XRoboToolkit应用并连接电脑的局域网IPv4
（用`hostname -I`查看；不要选择Docker网桥的172.17.0.1）。本次设置时电脑地址为`10.16.178.82`。
PC Service使用本机原安装`/opt/apps/roboticsservice`，SDK连接其127.0.0.1:60061服务。
仿真画面在电脑的Medibot实时窗口查看；此入口不增加头显内机器人相机视频回传。

| 操作 | 效果 |
|---|---|
| 启动或刚连接 | 保持当前姿态；不自动抬臂 |
| X / A | 分别让左 / 右臂缓慢到main的hands_up准备姿态 |
| 按住左 / 右握把 | 对应手臂从接手时的姿态增量跟随，含位置和旋转 |
| 松开握把 | 对应手臂保持，可重新摆放手柄后接手 |
| 左 / 右扳机 | 独立控制对应夹爪，按下闭合、松开张开 |
| 左摇杆前后 | 底盘前后，最大0.1m/s |
| 右摇杆左右 | 底盘旋转，最大0.2rad/s，向右为负yaw |

输入丢失或头显源时间戳停止推进时，手臂停止接受新目标，夹爪保留原目标，底盘超时停车。
恢复后先松开握把再按下，重新建立增量参考；不会自动继续断开前的手柄位移。
与main相比，仿真适配还改用当前物理URDF、按名称查询Placo关节索引、限制关节速度、
按当前URDF计算TCP偏移，并使用仿真时间推进准备姿态动作。

另开终端查看链路（不发送控制命令）：

```bash
/home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/sim2real/scripts/humble_exec.py -- \
  python3 /workspace/medibot/sim2real/scripts/pico_status.py
```

`xr.connected=true`表示收到持续推进的头显源数据；`ik.input_fresh=true`表示IK收到新鲜输入，
`ik.seeded=true`表示已收到仿真关节反馈。连接前两项为false属于等待头显状态。
日志在`../analysis/sim2real/pico/`。模拟输入全链路测试使用
`launch_pico.py --headless --mock-input`启动，再运行`validate_pico.py`；`--mock-input`仅用于测试。
实际头显连接、手柄坐标方向和操作手感需要用户戴上Pico验收；模拟数据测试不代表已经完成实机头显验证。
已通过13项模拟XR→ROS→main Placo→控制器→病房PhysX检查，报告为
`../analysis/sim2real/pico/pico_validation.json`，最终带实时窗口的录像为`pico_gui_control.mp4`，
代码及视频校验值为`pico_evidence.json`。20组Placo模型与URDF独立FK比较也已通过。

参考：[Isaac Sim 5.1 ROS环境](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_ros.html)、
[Humble SystemInterface](https://control.ros.org/humble/doc/api/classhardware__interface_1_1SystemInterface.html)。

## 扩展楼层场景

新增`--scene floor`，加载`medibot/ward/hospital_floor.usdc`，机器人默认位于共享走廊。
`launch_lowlevel.py`与`launch_pico.py`均支持该选项，默认场景保持原值。
程序状态新增场景名与环境USD校验值，便于区分实际加载的场景。
楼层的几何、物理、可达性与机器人运行检查位于`../ward/floor_output/`；
使用说明见`../ward/HOSPITAL_FLOOR_README.txt`。原`analysis/sim2real/validation.json`
保留为当时版本的六组控制验收记录，当前楼层的证据与代码校验值单独保存在
`../ward/floor_output/validation.json`。本次没有调整main对应的电机或遥操作参数。
