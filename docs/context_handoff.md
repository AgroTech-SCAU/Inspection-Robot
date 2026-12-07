# 上下文交接（新窗口用）

> 生成时间：2026-12-05。本文件用于把当前工作区的状态交接给新的对话窗口。正式使用说明见 `readme_temp.md`，开发计划见 `docs/plan.md`。

## 0. 快速恢复

```bash
cd /home/z/Documents/Projects/Inspection-Robot
source /opt/ros/humble/setup.bash
source install/setup.bash
source .venv/bin/activate        # 桥接节点依赖 venv 里的 mujoco 3.17.0
```

一键跑：

```bash
# 仿真 + 导航（可选 MuJoCo 窗口 / RViz）
ros2 launch inspection_robot_sim inspection_nav.launch.py use_rviz:=true viewer:=true

# 仿真 + 导航 + 多站巡检拍照
ros2 launch inspection_robot_mission inspection_mission.launch.py use_rviz:=true viewer:=true

# 仿真 + 导航 + 全屋覆盖
ros2 launch inspection_robot_mission coverage.launch.py use_rviz:=true viewer:=true

# 仿真 + 导航 + 手动三张拍摄（MuJoCo Control 滑动条摆臂，按 C 拍照）
ros2 launch inspection_robot_mission manual_inspect.launch.py

# 仿真 + RViz + 自动查看（回放最新 manual_poses_*.yaml，可加 capture:=true 重拍）
ros2 launch inspection_robot_mission replay_poses.launch.py
```

## 1. 项目与环境

- 花草巡检机器人仿真：MuJoCo 物理世界 + ROS 2 Humble 导航/任务。
- 环境：Ubuntu 22.04、ROS 2 Humble、MuJoCo 3.17.0、项目 venv Python 3.10（`.venv`）。
- 工作区：`/home/z/Documents/Projects/Inspection-Robot`。
- 包：
  - `inspection_robot_description`：整车 MJCF（履带底盘、六轴臂、腕部相机）。
  - `inspection_robot_sim`：世界、桥接、2D/3D 地图、ICP 定位、Nav2 参数与 launch。
  - `inspection_interfaces`：`SetArmPose` / `CaptureWrist` / `InspectThreeViews` 服务。
  - `inspection_robot_mission`：C++ 行为树任务 `mission_node`、Python 三视角服务节点 `three_view_inspector`、Python 覆盖驱动 `coverage_driver`、launch、行为树 XML。

## 2. 当前架构

- 导航仍是 **2D Nav2**：SmacPlanner2D + RPP，全局代价地图用静态地图 + `/scan`。
- 定位改为 **3D 点云 ICP**：`/points` + `/odom` 预测 → 对齐先验点云 `room_3d.npz` → 发布 `map→odom`。**AMCL 已停用**（参数和 launch 都移除）。
- 局部代价地图使用 `VoxelLayer` 订阅 `/points`，把花盆/枝叶作为 3D 障碍；`min_obstacle_height 0.10` 过滤地面。
- TF 链：`map→odom→base_footprint→base_link→chassis_cad_link→lidar_mount_link→lidar_link`；`base_footprint→base_link` z=0.2，雷达安装俯角 13°。

## 3. 本会话完成的工作

### 3.1 多站巡检 + 三视角模块（已稳定）

- 站点配置：`src/inspection_robot_mission/config/stations.yaml`，每站含 `goal`、可选 `face_yaw`，以及**正好 3 个** `views`（`name` + 固定 `arm_pose`）；不再支持 `look_yaw`，`mission_node` 严格校验每站 3 个视角。
- 模块拆分：
  - `mission_node`（C++）只负责导航、到站停稳、对准、调用三视角服务、记录结果与 manifest。
  - `three_view_inspector`（Python 独立节点）提供 `/inspect/three_views`：等待停稳 → 逐个 `/arm/set_pose` → `/wrist/capture` → 收臂；每视角最多重试 2 次，返回 `captured`、`image_paths`、`camera_poses`。
  - 服务定义 `inspection_interfaces/srv/InspectThreeViews.srv`；任务节点超时参数 `inspect_timeout_ms`（默认 90 s）。
- `mission_node` 到站流程：导航树（`Timeout(nav_timeout_ms)[Retry(3) NavigateToPose]` + `WaitUntilStopped`）→ `face_yaw` `Spin` → 异步调用 `/inspect/three_views` → 记录 → 下一站/返航；导航失败走 `AbortAndStow` 收臂并标记缺失。
- 导航阶段把 `yaw_goal_tolerance` 放宽到 3.15（只要求到点），到站后统一用 `face_yaw` + Spin 保证三个固定臂姿的朝向一致。
- 图像按站点归档：`inspection_records/<station>/<sim_time>_<view>.png|yaml`；整轮结束写 `inspection_records/manifest_<wall_ms>.yaml`（起止时间、站点状态、图像路径、相机位姿、`missing_views`）。
- 控制器 RPP、规划器 SmacPlanner2D、倒车返航（`allow_reversing: true`、`use_rotate_to_heading: false`）保持不变。
- 实测：两站各三视角一轮 `6/6` 视角、`0` 站点失败、返航成功；`group_b` 左右视角偏转从 ±0.5 收到 ±0.3 后画面包含植物。

### 3.2 3D 点云定位

| 文件 | 作用 |
| --- | --- |
| `src/inspection_robot_sim/scripts/lidar3d.py` | `mj_multiRay` 批量投射；16 线 × 240 方位、垂直视场 30°（中心 +13° 抵消安装俯角）、最远 8 m；命中车体的射线越过表面重投，返回传感器坐标系点 |
| `src/inspection_robot_sim/scripts/inspection_bridge` | 新增 `/points`（`PointCloud2`，frame `lidar_link`，5 Hz）；`/scan` 10 Hz；`cloud_*` 参数可调 |
| `src/inspection_robot_sim/scripts/generate_pointcloud_map.py` | 从二维地图自由区按 0.4 m 间距、0.62 m 净空采样位姿，用同一套射线生成先验点云；z 过滤 0.08~2.6 m、0.05 m 体素；输出 38 931 点的 `maps/room_3d.npz` |
| `src/inspection_robot_sim/scripts/pointcloud_localizer` | SE(2) 点对点 ICP（scipy `cKDTree`），20 Hz 发布 `map→odom`；另有 `/localization/fitness`、`/prior_map`；fitness > 0.12、内点 < 100 或单帧修正 > 0.5 m / 0.5 rad 时拒绝该帧 |
| `src/inspection_robot_sim/launch/inspection_nav.launch.py` | `map_server` + `lifecycle_manager_localization`（只管理 map_server）+ `pointcloud_localizer` + Nav2 `navigation_launch.py` + 桥接 |

关键配置：

- `nav2_params.yaml`：已删除 AMCL；局部代价地图 `plugins: [static_layer, voxel_layer, inflation_layer]`。
- VoxelLayer：`z_resolution 0.15`、`z_voxels 16`（Nav2 上限 16 层，覆盖 2.4 m）、`origin_z 0`、`min_obstacle_height 0.10`。
- 终点容差：`xy_goal_tolerance 0.08`、`yaw_goal_tolerance 0.1570796`（9°，原来 5° 会因停车点太贴花盆而反复磨蹭十几秒）。
- ICP 依赖：`scipy` 已装入 `.venv` 并写入 `requirements.txt`；系统 Python 也有 scipy 1.8。
- `/odom` 已从 MuJoCo 真值改为轮速航迹推算：集成左右轮 `qvel`，默认轮速噪声 0.05 rad/s、滑移 2%，首帧用真值对齐 odom 与 map；`odom_source:=truth` 可切回真值。带噪声后 ICP 稳态 fitness 仍约 0.005 m，`max_correction_xy/yaw` 0.5 未改动。

验证数据：

- 预置 `map→odom` 偏差 0.2 m / 9.7°，ICP 单帧修正 0.211 m / 9.15°；稳态 fitness 0.004 m、约 2 200 个内点。
- 完整巡检：去程 7.4 s、返航 6.9 s；相机世界位姿约 `(1.93, -0.09, 1.19)`。

### 3.3 全屋覆盖

| 文件 | 作用 |
| --- | --- |
| `src/inspection_robot_mission/scripts/coverage_driver` | 读二维地图生成蛇形路线；逐个发送 `NavigateToPose`；单点超时后取消并跳过；发布 `/coverage_path`（transient-local） |
| `src/inspection_robot_mission/launch/coverage.launch.py` | 用 `RewrittenYaml` 只对覆盖模式放宽容差（`xy 0.20`、`yaw 3.15` 即不关心朝向），再 include `inspection_nav`；12 s 后启动驱动 |

- 参数：`spacing 0.9`、`clearance 0.9`、`waypoint_timeout 45`、`retry_missed true`、`return_home true`、`home_x/home_y`。
- 每行从该行第一个/最后一个可达格均匀铺开；偶数行反向，形成往返蛇形。
- 每个途经点的朝向取“进入该点的行驶方向”，因为 RPP 在狭窄处不能原地转身。
- 第一轮未到达的点会按原索引排序后再试一次；再次失败才写入最终未到达列表。
- 实测：`spacing 1.5` 的 16 点路线，之前超时的 `(1.53, 2.03)` 在 9 s 内到达；默认 0.9 m 为 28 个覆盖点 + 1 个回家点。
- 覆盖模式只行驶，不伸臂拍照。

### 3.4 MuJoCo 窗口

- `inspection_bridge` 支持 `--viewer`；修正了 MuJoCo 3.17 的写法：`from mujoco import viewer as mujoco_viewer`（`mujoco` 子模块不会随 `import mujoco` 自动加载）。
- `inspection_bridge.launch.py` 新增 `viewer` 参数，并通过 `OpaqueFunction` 决定是否加 `--viewer`；`inspection_nav` / `inspection_mission` / `coverage` 都把 `viewer` 透传。
- 已验证：覆盖模式带窗口可正常起步；多站巡检带窗口可正常到站、拍照、返航。
- 注意：窗口由桥接进程持有，**关闭窗口会结束仿真与导航**。

### 3.5 文档

- `readme_temp.md`：项目现状、目录、构建、一键/分部分启动命令、话题服务表、限制与排障。

### 3.6 手动三张拍摄（MuJoCo 滑动条）

- `inspection_bridge` 新增：
  - `/wrist/image_raw`（`sensor_msgs/Image`，`rgb8`，默认 5 Hz，参数 `wrist_stream_hz`，0 关闭）；RViz 已加 `WristCamera` 显示。
  - `/arm/joint_target`（`Float64MultiArray`，6 个绝对关节角），直接写 `data.ctrl`，供滑动条增量控制。
  - MuJoCo 窗口 `launch_passive(..., key_callback=...)`：按 `C` 时置位标记，主循环发布 `/manual/capture_request`（`std_msgs/Empty`）。
- 手动 launch 默认同时启动 `rqt_image_view /wrist/image_raw` 作为独立大窗口（`image_window:=false` 关闭）。rqt 的启动器是 `#!/usr/bin/env python3`，venv 里没有 PySide2，所以该节点用 `additional_env` 强制系统 PATH；单独启动时也要在未激活 venv 的终端里运行。桥接的 `/wrist/image_raw` QoS 已改为 Reliable，RViz 的 Best Effort 订阅仍兼容。
- `manual_inspect` 节点（Python，无 GUI）：启动后先用 `NavigateToPose` 导航到 `station` 在 `stations.yaml` 里的 `goal`（默认 `group_a`，可传 `station:=group_b`），到站后用 `Spin` 转到 `face_yaw`，再停住并确认停稳；订阅 `/manual/capture_request` → `/wrist/capture` 拍照；拍满 3 张后发布全零 `home_pose` 收臂，下一次按 C 开始新一轮。
- `manual_inspect.launch.py`：仿真/导航/RViz + 手动节点，`viewer` 默认 `true`（滑动条在 MuJoCo 窗口里），导航阶段把 `yaw_goal_tolerance` 放宽到 3.15。
- 依赖：节点用 PyYAML 读站点配置，venv 需要 `pyyaml`（已加入 `requirements.txt`）。
- 位姿保存：桥接在每张图的 yaml 里写入六关节角 `joints`；`manual_inspect` 每轮第一张时记录 `map→base_footprint` 到 `base_pose`，并创建 `records_dir/<station>/session_<wall_ms>/`（通过 `CaptureWrist.folder` 传给桥接），三张图和 `manual_poses_<wall_ms>.yaml` 都落在该目录，拍满三张后重置，下一轮换新文件夹。
- 自动查看：`replay_poses` 节点读取该文件（`poses_file` 留空则取 `records_dir` 下最新文件）；若含 `base_pose`，先用 `NavigateToPose` 回到拍摄位置、`Spin` 转到当时朝向，再依次 `SetArmPose` 到保存位姿；没有 `base_pose` 的旧文件回退到该站点在 `stations.yaml` 的 `goal`；`dwell` 秒停留，`capture:=true` 时重拍（写到 `records_dir/<station>/replay_<时间>/`），最后回全零；`loop:=true` 循环。`replay_poses.launch.py` 负责拉起仿真/RViz，并把 `yaw_goal_tolerance` 放宽到 3.15。
- 摆臂限速：桥接参数 `arm_max_speed`（默认 1.0 rad/s）在 `/arm/set_pose` 里对 ctrl 做斜率限制，回放/三视角的关节运动明显变慢；实测大行程 3.56 s、中行程 1.35 s、小行程 0.95 s。设为 0 恢复原来的快速到位。
- 实测（无头按键替身）：启动后导航 group_a `(1.41, -0.90, 0.60)` 并到达，Spin 1.33 rad 对准雏菊后进入拍摄模式；连续三次发布 `/manual/capture_request` 得到 `photo_1..3` 和 `manual_poses_*.yaml`，关节回到全零；`replay_poses` 可依次回放三个位姿并收臂。

## 4. 关键参数与文件索引

- 世界：`src/inspection_robot_sim/worlds/inspection_room.xml`（8.4 × 6.0 m，柱 `(2.65,0.36)`、`(-1.68,1.68)`，植物 a1..a5 / b1..b4）。
- 2D 地图：`src/inspection_robot_sim/maps/room.pgm|room.yaml`（0.05 m/px，origin `[-4.2,-3.0,0]`）。
- 3D 地图：`src/inspection_robot_sim/maps/room_3d.npz`（38 931 点，0.05 m 体素）。
- Nav2 参数：`src/inspection_robot_sim/config/nav2_params.yaml`。
- 站点配置：`src/inspection_robot_mission/config/stations.yaml`（group_a/group_b，各三个固定臂姿）。
- RViz 配置：`src/inspection_robot_sim/config/inspection.rviz`（已加 `/points`、`/prior_map`、`/coverage_path`）。
- 记录目录：`inspection_records/<station>/<sim_time>_<view>.png|yaml`，整轮清单 `inspection_records/manifest_<wall_ms>.yaml`。
- 机器人 footprint：1.023 × 0.778 m，YAML 用 `[[0.512,0.389],[0.512,-0.389],[-0.512,-0.389],[-0.512,0.389]]`，padding 0.02。
- group_a 停车点 `(1.41, -0.90)`，`face_yaw 0.602` 正对右侧雏菊 pot_a2 `(2.19, -0.36)`，距花盆约 0.95 m，Spin 半径不会碰盆；到站后需原地转约 1.3 rad 才能正对。
- group_b 停车点 `(-0.17, 0.76)`，离 pot_b4 约 1.2 m，留出 Spin 转身空间；`face_yaw 2.667`，三视角臂姿 `front [0,2.7,2.8,-0.3,0,0]`、`left/right` 仅 joint1 ±0.3。

## 5. 已知问题与坑

1. **不能同时跑两个 `inspection_bridge`**：两个 `/clock` 和两套 TF 会让 Nav2 的 TF 来回跳，出现“原地上报到达”、控制循环掉速、返航卡死。测试前先确认 `ps` 里只有一个桥接。
2. 关闭 MuJoCo 窗口会终止桥接，整个 launch 的导航随之停止。
3. `VoxelLayer` 只支持 16 个 z 层，写 40 会报错并退化为 16 层；当前用 `z_resolution 0.15 × z_voxels 16`。
4. 覆盖模式和**多站巡检**都用 `RewrittenYaml` 临时改容差，只在该 launch 内生效；`nav2_params.yaml` 里的 8 cm / 9° 仍用于手动导航。多站任务把 `yaw_goal_tolerance` 放宽到 3.15，靠 `face_yaw` + Spin 对准。
5. 先验点云是在机器人骑乘高度（`qpos0` 的 z）下采样的；如果只改 x/y 而把 z 写成 0，车会陷进地面 0.2 m，点云会穿墙（已修复，勿回退）。
6. `scripts/pointcloud_localizer` 依赖 `scipy`；新机器必须跑 `./install.sh` 或在 venv 里装 `scipy`。
7. 房间布局改变后要重新生成两份地图（见第 6 节），否则 ICP 和 Nav2 都会对不上。
8. 仓库当前 `main` 有大量未提交改动，且有钩子禁止直接提交 `main`；本会话没有做任何 commit。
9. `/odom` 现在是轮速航迹推算，原地长时间静止也可能缓慢漂移；ICP 会持续拉回，但比较短时轨迹时不要把它当真值。需要真值用 `-p odom_source:=truth`。
10. `mission_node` 启动时若第一条 `/clock` 还没到，`now()` 为 0；代码会等时钟有效后再开始，manifest 的 `started_sim` 应约等于任务节点启动时刻。
11. Nav2 冷启动可能超过 12 s；`inspection_mission.launch.py` 已延迟 **35 s** 启动任务（此前 25 s 曾遇到首次 goal ack 20 s 超时）。若仍报“等待动作服务器超时”，继续加大 `TimerAction`。
12. `group_b` 的 Spin 需要 1.2 m 左右净空；把停车点挪近花盆会导致 Spin 被 VoxelLayer 挡住，此时任务只记录警告并继续拍照。

## 6. 常用命令

```bash
# 重新生成二维地图
.venv/bin/python src/inspection_robot_sim/scripts/generate_static_map.py

# 重新生成先验三维点云
.venv/bin/python src/inspection_robot_sim/scripts/generate_pointcloud_map.py

# 只检查定位
ros2 run tf2_ros tf2_echo map odom
ros2 topic echo /localization/fitness

# 只开桥接（带 MuJoCo 窗口）
ros2 run inspection_robot_sim inspection_bridge --viewer

# 手动触发一轮多站巡检
ros2 service call /mission/run std_srvs/srv/Trigger

# 单点导航（RViz 里用 2D Goal Pose，或）
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.3, y: 0.0}, orientation: {w: 1.0}}}}"

# 构建
colcon build --symlink-install
```

分部分启动的完整命令见 `readme_temp.md` 第 4 节。

## 7. 下一步可做

本轮已完成（2026-12-05）：多站多视角 + 按站归档 + manifest、导航失败收臂/缺失视角、覆盖补试、默认 RViz、噪声轮速里程计；三视角巡检拆成独立 `/inspect/three_views` 服务节点，两站各三视角实测 `6/6`；新增手动三张拍摄流程（MuJoCo Control 滑动条 + C 键拍照 + 自动收臂）。

剩余可做：

- 阶段 4：机械臂力矩/阻抗控制，触柱可退让。
- 在轮速 odom 上继续加 IMU 融合，或把轮速/IMU 协方差发布出来，替换当前固定噪声参数。
- 覆盖路线优化：1.5 m 试跑的 `(1.53, 2.03)` 已能到达，但 U 形掉头仍会掉速；可试更平滑的转弯过渡或降低 `spacing` 的端点密度。
- 性能：桥接每帧点云约 25 ms（5 Hz），Nav2 偶发控制循环掉速；如继续加负载可考虑降点云频率或线数。
- 巡检结果后处理：把 manifest 与图像接到病害检测/报告生成，或按站点做多轮定时任务。
- 多轮调度：当前 `/mission/run` 只能在结束后再触发一轮，可加定时器或任务队列。

## 8. 交接给新窗口的提示

- 所有说明、日志、注释以中文为主；代码注释沿用了仓库原有的英文风格。
- 改导航参数前先读 `nav2_params.yaml` 里的注释，尤其是 RPP 的 `allow_reversing` / `use_rotate_to_heading` 和 VoxelLayer 的 16 层限制。
- 测试前先清理残留进程：`ps -eo pid,args | grep -E "inspection_bridge|pointcloud_localizer|coverage_driver"`。
- 任何“到位后不结束/原地抖动”的现象，先怀疑 TF 有两个发布者或终点容差过紧，再怀疑控制参数。
