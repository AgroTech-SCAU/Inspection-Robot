# 仿真联调与验证记录

## AT 工作台联调

2026-12-12 在 ROS 2 Humble 和 MuJoCo 上通过 [AT 外置工程](../integration/at/README.md) 执行，使用本机通信和独立临时记录，未启用柔顺触柱

| 工况 | 结果 |
| --- | --- |
| 单站 A | 依次完成五个动作，3/3 张照片均能从本轮附件读取 |
| 双站 A → B | 复用停靠与取景任务，七个动作均确认停止，6/6 张照片可查看时间、相机位姿及关节数据 |
| 返航中隐藏本轮一张照片 | 到达起点并确认收臂，最终进入缺拍分支，标出 A 站正视图，另外 2 张仍可预览 |
| 拍摄中取消 | 确认停稳和收臂，流程停止，未下发返航动作 |
| 原生对照 | 独立启动自主巡检，两站 6/6 并返航 |

初次使用 Cyclone DDS 的本机通信时发现可用进程索引不足，模板在用户未指定 Cyclone 配置时为仿真进程提高索引上限，随后连续完成上述工作台工况

## 柔顺控制与本轮验证

本节记录 2026-12-10 的 ROS 2 Humble 和 MuJoCo 实跑，复现入口见[柔顺触柱演示](../README.md#自主巡检与柔顺触柱演示)

[MuJoCo 适配层](../src/inspection_robot_sim/src/serial_arm_mujoco.cpp) 链接独立 SDK 的 `libserial_arm_core.so`，用 `serial_arm::JointCtrller` 处理关节位置、速度、执行器力矩和模型偏置力矩，并将 MIT 指令转换为关节力矩

[六轴增益](../src/inspection_robot_sim/config/dm_arm_impedance.yaml) 按 J1 至 J6 排列，`Kp` 单位为 `N·m/rad`，`Kd` 单位为 `N·m·s/rad`

| 模式 | Kp | Kd |
| --- | --- | --- |
| `COMPLIANT`，真机柔顺测试参数 | `[35, 45, 85, 25, 15, 10]` | `[1.2, 2.5, 4.0, 1.0, 0.5, 0.2]` |
| `RIGID`，仿真到位保持 | `[80, 140, 150, 65, 24, 10]` | `[10, 13, 7, 1.8, 0.65, 0.35]` |

- 远端接触力达到 1 N 后进入退让，J5 的退让偏移上限为 0.90 rad，接触力达到 12 N 时结束扫动并尝试收臂
- 整腕越过柱边至少 55 mm、法向力低于 0.2 N 后开始回正，CSV 中的 `distal_pass_m` 是整段远端几何边界到柱子远侧面的有符号距离
- 扫动结束、腕部退让偏移范数小于 0.06 rad、最大关节误差小于 0.10 rad、最大关节速度小于 0.25 rad/s，并且整腕仍在柱边之外且已卸载时，切换刚性对位
- 刚性对位后，最大关节误差小于 0.03 rad 且最大关节速度小于 0.05 rad/s，连续满足三个控制周期，才交给拍照服务

### 回放与原图

| 实跑材料 | 结果 |
| --- | --- |
| 固定视角柔顺片段 | 仿真 58.04 s 触柱、61.56 s 整腕过柱并回正、62.36 s 切刚性、62.54 s 拍下第一张，触柱力峰值 8.95 N |
| 全流程录像与腕部原图 | 重新运行同一版配置，记录实际底盘和关节轨迹，两站 6/6 视角、0 站点失败并成功返航，触柱力峰值 8.40 N |

本轮本地交付包 `outputs/column-demo/hardware-compliance/Inspection-Robot-Simulation.zip` 内有 7.32 秒的固定视角柔顺 MP4、76.60 秒的全流程 MP4 以及 A 区和 B 区正面、左侧和右侧各一张 640 × 480 PNG

柔顺片段在触柱、过柱和切换刚性时短暂停帧，六轴跟踪误差和柱面法向力来自本地 `outputs/column-demo/hardware-compliance/arm_contact.csv`

全流程视频和六张原图对应同一次重跑，任务清单和原始文件保存在该目录下的 `full-recording/`

## 早期单站与覆盖联调记录

> 以下为 2026-12-04 阶段 2 至 3.5 的历史记录，配置和验收结果以各节记录时的场景为准

- 日期：2026-12-04
- 范围：相对 `first commit` 新增的 26 个文件，以及为接入这些文件修改的 9 个既有文件
- 完成内容：阶段 2 已知地图导航、阶段 3 单站巡检行为树、阶段 3.5 三维点云定位，另含全屋覆盖工具与测试/CI

## 一、新增文件

### 1. inspection_interfaces，4 个

| 文件 | 内容 |
| --- | --- |
| `CMakeLists.txt` | 用 `rosidl_generate_interfaces` 生成两个服务 |
| `package.xml` | 声明 `rosidl_default_generators`、`geometry_msgs` 依赖 |
| `srv/SetArmPose.srv` | 请求 6 个关节角与超时，返回成功标志和说明 |
| `srv/CaptureWrist.srv` | 请求站点与视角，返回图像路径、相机位姿和说明 |

### 2. inspection_robot_mission，7 个

| 文件 | 内容 |
| --- | --- |
| `CMakeLists.txt` | 构建 `mission_node`，安装行为树、launch 和覆盖脚本 |
| `package.xml` | 声明 BehaviorTree.CPP v3、Nav2 行为树、接口包等依赖 |
| `src/mission_node.cpp` | 注册自定义 BT 节点，加载行为树，提供 `/mission/run` 服务 |
| `behavior_trees/single_station.xml` | 单站巡检行为树 |
| `launch/inspection_mission.launch.py` | 启动导航栈与单站巡检任务 |
| `launch/coverage.launch.py` | 启动导航栈与全屋覆盖驱动 |
| `scripts/coverage_driver` | 按地图自由区生成 boustrophedon 路线，调用 Nav2 `FollowWaypoints` |

行为树流程

```text
Fallback
├─ Sequence 正常巡检
│  ├─ CheckStation
│  ├─ Retry(3)[NavigateToPose 到站]
│  ├─ WaitUntilStopped
│  ├─ Timeout(10s)[SetArmPose 伸臂]
│  ├─ CaptureWrist
│  ├─ Timeout(10s)[RetractArm 收臂]
│  └─ Retry(3)[NavigateToPose 返航]
└─ Sequence 失败兜底
   ├─ RetractArm
   └─ AlwaysFailure
```

`mission_node` 复用 Nav2 的 `NavigateToPose` 行为树节点，自行实现 `CheckStation`、`WaitUntilStopped`、`SetArmPose`、`CaptureWrist`，`WaitUntilStopped` 要求线速度和角速度连续 0.3 s 低于阈值，任意环节失败时 `Fallback` 先执行收臂

### 3. inspection_robot_sim，12 个

| 文件 | 内容 |
| --- | --- |
| `scripts/generate_static_map.py` | 从 MuJoCo 世界 XML 读取墙、柱、花盆，生成 8.4×6.0 m 二维地图 |
| `maps/room.pgm` | 生成的占据栅格地图 |
| `maps/room.yaml` | 地图元数据，分辨率 0.05 m/px，原点 `[-4.2, -3.0]` |
| `config/nav2_params.yaml` | Nav2 参数：SmacPlanner2D、RPP 控制器、VoxelLayer、9° 航向容差 |
| `scripts/lidar3d.py` | 16 线激光射线投射，实时桥接与离线建图共用 |
| `scripts/generate_pointcloud_map.py` | 在地图自由区采样位姿，生成先验三维点云地图 |
| `maps/room_3d.npz` | 先验点云地图，38 931 点，0.05 m 体素 |
| `scripts/pointcloud_localizer` | SE(2) 点对点 ICP，发布 `map→odom` |
| `scripts/inspection_bridge` | MuJoCo↔ROS 2 桥接，发布 `/clock` `/odom` `/imu` `/scan` `/points` `/joint_states` `/tf`，提供伸臂与拍照服务 |
| `scripts/scene_loader.py` | 统一场景加载入口 |
| `launch/inspection_bridge.launch.py` | 单独启动桥接节点，支持 `records_dir` |
| `launch/inspection_nav.launch.py` | 启动桥接、地图服务、ICP 定位、Nav2，可选 RViz |

定位链路：`lidar3d.py` 以 `mj_multiRay` 投射 16 线 × 240 方位、垂直 30°、最远 8 m 的射线，并越过机器人自身表面重投，`generate_pointcloud_map.py` 按 0.62 m 净空、0.4 m 间距采样位姿，用同一套射线生成先验地图，`pointcloud_localizer` 以 `/odom` 为预测，将 `/points` 变换到 `map` 后做 ICP，fitness、内点数或单帧修正量超限时丢弃该帧

桥接节点发布固定 TF 链 `base_footprint → base_link → chassis_cad_link → lidar_mount_link → lidar_link → imu_link`，不发布 `map→odom`，`SetArmPose` 等待关节误差小于 0.08 rad 才返回成功，`CaptureWrist` 离屏渲染腕部相机，图像按“仿真时间_站点_视角”命名，并写出带相机位姿的 YAML

### 4. inspection_robot_description，1 个

| 文件 | 内容 |
| --- | --- |
| `mjcf/sensors.xml` | 定义 IMU 陀螺仪/加速度计、底盘位姿与速度、轮速传感器 |

### 5. 测试与 CI，2 个

| 文件 | 内容 |
| --- | --- |
| `tests/test_scene.py` | 校验执行器、相机、传感器数量，推进物理步检查数值稳定 |
| `.github/workflows/smoke.yml` | Ubuntu 22.04 + Python 3.10 安装依赖并运行单元测试 |

## 二、配套修改

| 文件 | 内容 |
| --- | --- |
| `.gitignore` | 忽略 `inspection_records/` |
| `install.sh` | 修复多架构下 `dpkg-query` 状态误判 |
| `requirements.txt` | 增加 `scipy>=1.8` |
| `mjcf/chassis.xml` | `lidar_mount` 站点改为 `lidar_link`，新增 `imu_link` |
| `mjcf/robot.xml` | 引入 `sensors.xml` |
| `inspection_robot_sim/CMakeLists.txt` | 安装 launch、config、maps 与新增脚本 |
| `inspection_robot_sim/package.xml` | 补齐 ROS 2、Nav2、Python 依赖 |
| `scripts/inspection_sim` | 场景加载改由 `scene_loader.py` 提供 |
| `docs/plan.md` | 更新已完成阶段与验证记录 |

## 三、运行方式

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src
source install/setup.bash
source .venv/bin/activate

ros2 launch inspection_robot_mission inspection_mission.launch.py
ros2 launch inspection_robot_mission coverage.launch.py

python src/inspection_robot_sim/scripts/generate_static_map.py
python src/inspection_robot_sim/scripts/generate_pointcloud_map.py
```

## 四、验证记录

- 静态地图：8.4 × 6.0 m、0.05 m/px，柱与花盆位置和世界坐标一致
- 导航到点：到达误差约 0.12 m，返航残差约 0.08 m，无碰撞、无恢复行为
- 单站巡检：约 15.5 s 完成，去程 8.5 s、倒车返航 7.5 s，图像与位姿正常落盘
- 点云定位：预置 0.2 m / 9.7° 偏差，单帧修正 0.211 m / 9.15°，稳态 fitness 0.004 m、约 2 200 个内点
- 完整巡检：去程 7.4 s、返航 6.9 s，终点误差约 5.7 cm
- 单元测试：`tests/test_scene.py` 全部通过

## 五、下一步工作

按优先级从高到低推进

### 5.1 同一站点多视角拍照

- 把 `CaptureWrist` 从单次调用扩展为按视角列表依次执行，视角可配置为 `front`、`side`、`top` 等
- 行为树中增加视角循环，或由任务节点内部遍历视角列表
- 桥接节点继续按“仿真时间_站点_视角”命名落盘，保证每个视角都有独立图像和相机位姿
- 验收：单站一次任务产出多张不同视角图像，文件名和 YAML 能对应到站点与视角

### 5.2 多站巡检编排与运行清单

- 新增站点配置文件，记录站点名、停车位姿、观察关节角、视角列表
- 行为树改为按站点列表循环，或为每个站点实例化子树
- 每轮任务结束时生成 manifest（JSON 或 YAML），记录任务时间、站点、视角、图像路径、相机位姿和成功/失败状态
- 验收：一条命令跑完全部站点，manifest 可直接回查整轮结果

### 5.3 失败恢复

- 每个站点独立记录结果，单站失败不终止整轮任务
- 导航失败按重试上限处理，超过上限后记录原因并跳到下一站
- 机械臂动作失败时仍先执行收臂，再写入失败记录
- 验收：堵路场景下已完成站点的图像保留，失败站点和原因写入 manifest

### 5.4 机械臂柔顺接触

该项已接入，实施方式及实跑结果见[柔顺控制与本轮验证](#柔顺控制与本轮验证)

### 5.5 定位鲁棒性

- 给 `/odom` 加入轮速、IMU 噪声和打滑模型，替换当前直接使用仿真真值的做法
- 在噪声条件下测试 ICP 的 fitness、内点数和单帧修正门限，必要时增加重定位或保护逻辑
- 把“房间布局变化后重新生成先验点云地图”的流程固化为脚本步骤
- 验收：引入里程计噪声后完整巡检仍能到站，`map→odom` 不出现跳变

### 5.6 测试与工程化

- 增加 ICP 单帧收敛测试、行为树失败兜底测试、服务超时测试
- CI 在现有场景测试之外，补充 ROS 包构建或脚本级定位测试
