# 花草巡检机器人开发计划

当前开发基线为 `0.1.0`。已建立可在协会成员机器上独立安装的 MuJoCo 场景，下一步是在同一间房内完成第一次自主停车拍照。

## 已完成

- 将 Aldoubt 的履带底盘 CAD、DM-Arm 六轴模型和腕部相机装入同一物理世界，保留资产来源和安装假设
- 搭建平整地砖房间、两根 10 × 10 cm 承重柱和两组共九盆植物，支持手动驾驶、关节摆姿及腕部 RGB 快照
- 按 colcon 布局拆分模型与仿真包，提供源码和 ROS 2 包入口、独立安装脚本和协会协作配置
- 阶段 0：`install.sh` 多架构误判修复、场景单元测试、GitHub Actions 冒烟构建
- 阶段 1：二维激光（360 束）、IMU、关节状态与轮式里程计；ROS 2 桥接节点发布 `/clock` `/odom` `/imu` `/scan` `/joint_states` `/tf`，订阅 `/cmd_vel`
- 阶段 2：由世界文件生成 8.4 × 6.0 m 静态地图；Nav2 参数与 `inspection_nav.launch.py`；从原点导航到 `(1.3, 0.0)` 到点误差约 0.12 m，返航后残差约 0.08 m，全程无碰撞、无恢复行为
- 阶段 3：`inspection_interfaces` 服务、`inspection_robot_mission` 行为树、桥接节点伸臂与拍照服务；端到端跑通“到站-停稳-伸臂-拍照-收臂-返航”，图像与相机位姿落盘至仓库根目录 `inspection_records/`
- 阶段 3 验证记录：控制器切换为 RPP、规划器切换为 SmacPlanner2D；任务约 15.5 s 完成，去程 8.5 s、倒车返航 7.5 s；腕部图像 `019699999999_group_a_front.png`，相机世界位姿 `(1.93, -0.03, 1.19)`；返航终点误差约 5.7 cm，`map→odom` 最终偏差小于 0.2°
- 阶段 3.5：三维点云定位。桥接节点用 `mj_multiRay` 发布 16 线 × 240 方位、垂直 30°、8 m 的 `/points`（5 Hz）；`generate_pointcloud_map.py` 在二维地图自由区按 0.4 m 采样、以同一套射线生成先验点云 `maps/room_3d.npz`（38 931 点 @ 0.05 m）；`pointcloud_localizer` 用 SE(2) ICP 对齐 `/points` 与先验地图并发布 `map→odom`，AMCL 停用；局部代价地图改用 `VoxelLayer` 订阅 `/points`，`min_obstacle_height 0.10` 过滤地面
- 阶段 3.5 验证记录：给 `map→odom` 预置 0.2 m / 9.7° 偏差，ICP 单帧修正 0.211 m / 9.15°，稳态 fitness 0.004 m、约 2 200 个内点；完整巡检去程 7.4 s、返航 6.9 s，腕部图像 `020419999999_group_a_front.png`，相机世界位姿 `(1.93, -0.09, 1.19)`

## 路线图

| 阶段 | 目标 | 主要产物 | 完成标志 |
| --- | --- | --- | --- |
| 0 基线兜底 | 任意成员机器可复现安装 | `install.sh`、`tests/test_scene.py`、CI 冒烟 | 全新环境一键安装并通过测试 |
| 1 传感器与桥接 | 机器人具备导航所需的最小感知 | 激光/IMU/里程计、ROS 2 桥接、launch | `/scan` `/odom` `/tf` 连续可用 |
| 2 已知地图导航 | Nav2 在静态地图上把车开到花盆旁 | 静态地图、Nav2 参数、导航 launch | 自主到达停车点且不碰柱/盆 |
| 3 单站巡检行为树 | 到站-停稳-伸臂-拍照-收臂-返航 | 接口包、BT.CPP 任务包、桥接服务 | 一次启动完成单站巡检并落盘图像 |
| 3.5 三维点云定位 | 用 3D 雷达点云确定位置 | 3D 射线模块、先验点云地图、ICP 定位节点 | 点云定位发布 `map→odom`，巡检仍可跑通 |
| 3.6 全屋覆盖 | 自动走遍整间屋子的可达区域 | 覆盖路线生成与执行节点、`coverage.launch.py` | 一条命令自动蛇形扫完整个房间 |
| 4 柔顺接触与多站 | 接触安全、多站多视角、容差标定 | 力矩/阻抗控制、站点配置、标定记录 | 触柱可退让，多站轮次可归档 |

## 阶段 2 · 已知地图导航

### 2.1 静态地图

- 由 `worlds/inspection_room.xml` 解析墙体、两根柱和九盆植物的位置，生成 8.4 × 6.0 m、0.05 m/px 的地图
- 文件：`src/inspection_robot_sim/scripts/generate_static_map.py`、`src/inspection_robot_sim/maps/room.pgm`、`maps/room.yaml`
- 用途：给全局代价地图提供固定障碍，避免依赖激光在 0.93 m 高度是否扫到花盆
- 验收：`origin [-4.2, -3.0, 0]`、`resolution 0.05`、地图内柱与盆的位置和世界坐标一致

### 2.2 Nav2 参数

- 文件：`src/inspection_robot_sim/config/nav2_params.yaml`
- 关键配置：`use_sim_time`、`base_footprint`、`/odom`、`/scan`、矩形 footprint `1.023 × 0.778 m`、AMCL 初始位姿原点
- 局部代价地图使用滚动窗口 + 激光障碍层，全局代价地图使用静态地图 + 激光障碍层，膨胀半径按最小通道宽度设置
- 验收：`map_server` 加载地图，`amcl` 在原点收敛，两个代价地图的 footprint 与实际碰撞代理一致

### 2.3 启动组装

- 文件：`src/inspection_robot_sim/launch/inspection_nav.launch.py`
- 内容：MuJoCo 桥接 + `nav2_bringup`（map_server、amcl、planner、controller、bt_navigator、behavior server）+ 可选 RViz
- 参数：`map`、`params_file`、`use_rviz`、`viewer`
- 验收：一条命令启动后 `ros2 lifecycle get` 全部为 `active`，RViz 中地图、激光、TF、机器人 footprint 正确显示

### 2.4 闭环验证

- 用 `NavigateToPose` 从原点导航到第一组花盆前（约 `(1.3, 0.0)`，朝向花盆）
- 记录到达时的 `/odom` 位姿、规划路径、是否触发恢复行为
- 验收：到达误差小于 0.15 m / 0.1 rad，全程不接触柱、盆、墙；堵路时导航失败并停在障碍前

## 阶段 3 · 单站巡检行为树

### 3.1 接口包

- 新增 `src/inspection_interfaces`（`ament_cmake`）
- 服务：`SetArmPose.srv`（目标关节角 + 超时）、`CaptureWrist.srv`（返回图像路径 + 相机位姿）
- 消息：`StationResult.msg`（站点、视角、图像路径、时间戳、位姿）

### 3.2 任务包

- 新增 `src/inspection_robot_mission`（`ament_cmake`、C++17、`behaviortree_cpp_v3`、`nav2_behavior_tree`）
- `behavior_trees/single_station.xml`：`Sequence[CheckStation, Retry(3)[NavigateToPose], WaitUntilStopped, Timeout[SetArmPose], CaptureWrist, RetractArm, NavigateHome]`
- `mission_node.cpp`：加载 XML、注册自定义节点、暴露 `/mission/run` 动作或服务
- 自定义节点：`WaitUntilStopped`（连续 N 帧速度低于阈值）、`SetArmPose`、`CaptureWrist`
- 失败兜底：`Fallback` 先收臂再报告失败，机械臂不留在伸展状态

### 3.3 桥接服务

- `inspection_bridge` 增加 `SetArmPose` 与 `CaptureWrist` 服务
- `SetArmPose` 将目标关节角写入 MuJoCo 位置执行器并等待到位
- `CaptureWrist` 在停稳时刻渲染一帧腕部图像，返回文件路径与相机世界位姿

### 3.4 验收

- 一次启动，从原点出发到第一组花盆前停车，伸臂拍下一张可回溯到站点和视角的图像，收臂返回原点
- 用堵路场景检查导航失败时机械臂保持收纳
- 图像文件包含站点、视角、时间戳，能通过日志或 YAML 回查

## 阶段 3.5 · 三维点云定位

- 目的：不再依赖二维激光的似然场，改用多线激光点云与先验地图匹配来确定 `map→odom`；Nav2 仍做二维规划，3D 只负责定位与障碍感知
- 传感器：`scripts/lidar3d.py` 用 `mj_multiRay` 批量投射 16 线 × 240 方位、垂直视场 30°（中心 +13° 抵消雷达安装俯角）、最远 8 m；命中机器人自身的射线越过表面重投，避免车体和机械臂进入点云。桥接节点以 5 Hz 发布 `/points`（frame `lidar_link`）
- 先验地图：`scripts/generate_pointcloud_map.py` 读取二维地图自由区并按 0.62 m 净空、0.4 m 间隔采样位姿，用同一套射线积累世界点，按 `0.08 m ≤ z ≤ 2.6 m` 过滤地面、0.05 m 体素下采样后写 `maps/room_3d.npz`
- 定位：`scripts/pointcloud_localizer` 以 `/odom` 经 TF 得到预测位姿，把点云变换到 `map` 后做 SE(2) 点对点 ICP，发布 `map→odom`（20 Hz）；fitness、内点数和单帧修正量超限时拒绝该帧。AMCL 已从参数与 launch 中移除，避免同一 TF 边出现两个发布者
- 感知：局部代价地图把 `ObstacleLayer` 换成 `VoxelLayer`，订阅 `/points`，`min_obstacle_height 0.10`、`z_voxels 16`、`z_resolution 0.15`（Nav2 体素网格上限 16 层，覆盖 2.4 m），让花盆与枝叶以三维体素进入代价地图
- 验收：预置 0.2 m / 9.7° 的初始偏差，ICP 单帧收敛；巡检全程 fitness 稳定在 0.004 m；到站、拍照、返航与阶段 3 一致

## 阶段 3.6 · 全屋覆盖

- 目的：不做站点选择，自动把车开遍整间屋子的可达区域，用于巡检前的巡检位踩点、建图核对或日常巡场
- 路线：`scripts/coverage_driver` 读取二维地图，按 `clearance`（默认 0.9 m）筛出 footprint 能进入的自由单元，再按 `spacing`（默认 0.9 m）生成蛇形往返路线；`/coverage_path` 以 transient-local 发布，RViz 可直接叠加查看
- 执行：逐个发送 `NavigateToPose`，每个点默认 30 s 超时；到不了的点记录后跳过，不阻塞整轮。覆盖模式通过 `RewrittenYaml` 把 `xy_goal_tolerance` 放宽到 0.15 m、`yaw_goal_tolerance` 设为 3.15 rad（不关心朝向），巡检任务的严格容差不受影响
- 启动：`ros2 launch inspection_robot_mission coverage.launch.py`，参数 `spacing`、`clearance`、`waypoint_timeout`、`return_home`
- 验收：spacing 1.5 m 的 15 点试跑约 163 s，14 个点到达、1 个点超时被跳过；最后一点回到原点

## 阶段 4 · 柔顺接触与多站

- 为 `SerialArm-Core` 的关节阻抗控制接入 MuJoCo 的力矩执行器，记录触柱时的关节让步、停止推进和卸载过程
- 为各花盆群配置可复现的观察姿态，扩展到多站多视角；完整轮次按站点归档图像，异常轮次记录漏拍的视角
- 用仿真测得的停车误差、相机视场和整臂到柱子的净空，确定各站点的位置与朝向容差
