# Inspection-Robot 临时说明

花草巡检机器人的 MuJoCo + ROS 2 Humble 仿真项目。履带底盘在 8.4 × 6.0 m 的地砖房间内自主导航，用多线激光点云定位，按站点配置完成多站、多视角巡检拍照，也可以自动走遍整间屋子。

> 这份文档描述当前工作区的实际状态；正式说明见 `README.md`，开发进度见 `docs/plan.md`。

## 1. 现在有什么

| 模块 | 状态 | 说明 |
| --- | --- | --- |
| 仿真世界 | 可用 | 地砖房间、两根 10 × 10 cm 承重柱、两组共九盆植物、履带底盘 + 六轴臂 + 腕部相机 |
| 传感器 | 可用 | 二维激光 `/scan`、16 线三维点云 `/points`、IMU、轮式里程计、关节状态 |
| 地图 | 可用 | 二维占据地图 `room.pgm/room.yaml`；先验三维点云 `room_3d.npz` |
| 定位 | 可用 | 点云 ICP 对齐先验地图并发布 `map→odom`，AMCL 已停用 |
| 导航 | 可用 | Nav2：SmacPlanner2D + RPP，局部代价地图使用 3D `VoxelLayer` |
| 多站巡检 | 可用 | 站点配置化，每站三个固定臂姿；到站停稳后调用独立三视角服务拍照，图像按站点归档并写运行 manifest |
| 手动拍摄 | 可用 | MuJoCo 窗口 Control 滑动条控制六关节，RViz 看腕部实时画面，按 C 拍照，三张后自动收臂 |
| 全屋覆盖 | 可用 | 读取二维地图生成蛇形路线，逐点导航，超时自动跳过并补试一次 |

### 目录结构

```text
Inspection-Robot/
├── install.sh                         # 首次安装（venv + MuJoCo 依赖）
├── launch.sh                          # 直接打开 MuJoCo 交互窗口
├── requirements.txt                   # mujoco、scipy
├── src/
│   ├── inspection_robot_description/  # 整车 MJCF、机械臂、网格
│   ├── inspection_robot_sim/          # 世界、桥接、地图、定位、Nav2 参数与 launch
│   │   ├── launch/
│   │   │   ├── inspection_bridge.launch.py
│   │   │   └── inspection_nav.launch.py
│   │   ├── config/nav2_params.yaml
│   │   ├── maps/room.pgm · room.yaml · room_3d.npz
│   │   └── scripts/
│   │       ├── inspection_sim            # MuJoCo 窗口 / 快照
│   │       ├── inspection_bridge         # ROS 2 桥接
│   │       ├── lidar3d.py                # 3D 射线
│   │       ├── pointcloud_localizer      # ICP 定位
│   │       ├── generate_static_map.py    # 生成二维地图
│   │       └── generate_pointcloud_map.py# 生成先验点云
│   ├── inspection_interfaces/          # SetArmPose / CaptureWrist / InspectThreeViews 服务
│   └── inspection_robot_mission/       # 多站行为树任务 + 三视角服务 + 全屋覆盖
│       ├── config/stations.yaml        # 站点、三视角与固定 arm_pose
│       ├── behavior_trees/single_station.xml  # 旧单站示例（mission_node 已改为运行时生成）
│       ├── launch/inspection_mission.launch.py · coverage.launch.py
│       └── scripts/three_view_inspector · manual_inspect · coverage_driver
├── inspection_records/                 # 巡检图像与元数据（已忽略提交）
└── docs/plan.md
```

## 2. 环境与构建

已验证 Ubuntu 22.04 + ROS 2 Humble + Python 3.10。首次使用：

```bash
./install.sh          # 创建 .venv，安装 MuJoCo 等依赖
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

**每次新开终端**都要先加载环境，缺一不可：

```bash
cd /home/z/Documents/Projects/Inspection-Robot
source /opt/ros/humble/setup.bash
source install/setup.bash
source .venv/bin/activate     # 桥接节点需要 venv 里的 mujoco
```

只打开 MuJoCo 窗口看场景（不涉及 ROS）时，直接用 `./launch.sh` 即可。

## 3. 一键启动

### 3.1 仿真 + 导航（默认不跑任务）

```bash
ros2 launch inspection_robot_sim inspection_nav.launch.py use_rviz:=true viewer:=true
```

这一条会启动：MuJoCo 桥接、`map_server`、ICP 定位、Nav2（规划器/控制器/行为树导航）、RViz。默认不跑任务，用 RViz 的 “2D Goal Pose” 或命令行给目标点。`use_rviz:=true` 打开 RViz，`viewer:=true` 再打开 MuJoCo 交互窗口，可以同时看物理场景和代价地图/路径。

常用参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_rviz` | `false` | 是否打开 RViz |
| `viewer` | `false` | 是否打开 MuJoCo 交互窗口 |
| `map` | `maps/room.yaml` | 二维静态地图 |
| `map_3d` | `maps/room_3d.npz` | ICP 使用的先验点云 |
| `params_file` | `config/nav2_params.yaml` | Nav2 参数 |
| `records_dir` | `$PWD/inspection_records` | 拍照输出目录 |

### 3.2 仿真 + 导航 + 多站巡检（展示导航功能）

```bash
ros2 launch inspection_robot_mission inspection_mission.launch.py use_rviz:=true viewer:=true
```

约 35 s 后自动执行一轮：按 `config/stations.yaml` 依次到站 → 停稳 → 必要时原地转向 → 调用独立的三视角巡检服务（伸臂到三个位姿、逐个拍照、收臂），全部站点结束后返航。图像按站点归档，整轮结束后写 `manifest_<时间戳>.yaml`。默认两站各三个视角：

| 站点 | 停车点 | 视角 | 说明 |
| --- | --- | --- | --- |
| `group_a` | `(1.41, -0.90, 0.60)` | `front` / `left` / `right` | 车头正对右侧雏菊 pot_a2，左右偏转覆盖邻近花盆 |
| `group_b` | `(-0.17, 0.76, 1.79)` | `front` / `left` / `right` | 对 pot_b4 的近景与左右偏转 |

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `stations_file` | `config/stations.yaml` | 站点配置文件 |
| `autostart` | `true` | 启动后自动执行一轮 |
| `continue_on_failure` | `true` | 单站失败后继续下一站 |
| `nav_timeout_ms` | `120000` | 单站导航超时（毫秒），超时后收臂并标记失败 |
| `inspect_timeout_ms` | `90000` | 三视角巡检服务超时（毫秒） |
| `exit_after_run` | `false` | 一轮结束后退出任务节点（无头测试用） |
| `use_rviz` | `false` | 是否打开 RViz |
| `viewer` | `false` | 是否打开 MuJoCo 交互窗口 |
| `records_dir` | `$PWD/inspection_records` | 输出目录 |

站点配置示例：

```yaml
stations:
  - name: group_a
    goal: {x: 1.41, y: -0.90, yaw: 0.602}
    face_yaw: 0.602            # 车头正对右侧雏菊 pot_a2              # 到站后先转到这个朝向
    views:
      - name: front
        arm_pose: [0.0, 2.2, 2.4, -0.8, 0.0, 0.0]
      - name: left
        arm_pose: [0.5, 2.2, 2.4, -0.8, 0.0, 0.0]
      - name: right
        arm_pose: [-0.5, 2.2, 2.4, -0.8, 0.0, 0.0]
  - name: group_b
    goal: {x: -0.17, y: 0.76, yaw: 1.790}
    face_yaw: 2.667
    views:
      - name: front
        arm_pose: [0.0, 2.7, 2.8, -0.3, 0.0, 0.0]
      - name: left
        arm_pose: [0.3, 2.7, 2.8, -0.3, 0.0, 0.0]
      - name: right
        arm_pose: [-0.3, 2.7, 2.8, -0.3, 0.0, 0.0]
```

每个站点必须正好 3 个视角。`mission_node` 到站后调用 `/inspect/three_views`，由独立的 `three_view_inspector` 节点完成“停稳确认 → 逐个 `SetArmPose` → `CaptureWrist` → 收臂”，失败视角会重试一次并返回 `captured=false`。任务模式把 `yaw_goal_tolerance` 放宽到 3.15（只要求到点），再用 `face_yaw` 原地 Spin 保证三个固定臂姿的朝向一致。

### 3.3 仿真 + 导航 + 全屋覆盖（展示全屋巡检，机械臂不动）

```bash
ros2 launch inspection_robot_mission coverage.launch.py use_rviz:=true viewer:=true
```

机器人按二维地图自动生成蛇形路线，逐点导航走遍全屋，遇到到不了的点超时后跳过，第一轮结束后会自动补试一次未到达的点，最后可回原点。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `spacing` | `0.9` | 途经点间距（米），默认约 28 个点 |
| `clearance` | `0.9` | 离障碍最小净空（米） |
| `waypoint_timeout` | `45.0` | 单点超时（秒），超时跳过 |
| `retry_missed` | `true` | 第一轮未到达的点是否再试一次 |
| `return_home` | `true` | 结束后返回原点 |
| `use_rviz` | `false` | 是否打开 RViz，可看 `/coverage_path` |
| `viewer` | `false` | 是否打开 MuJoCo 交互窗口 |


### 3.4 手动三张拍摄（示教模式）

```bash
ros2 launch inspection_robot_mission manual_inspect.launch.py
```

流程是：**先导航到 `station` 在 `stations.yaml` 中配置的 `goal`，到站停稳后再进入拍摄模式**：

1. 任务节点向 `navigate_to_pose` 发送目标（导航阶段只要求到点，`yaw_goal_tolerance` 放宽到 3.15）。
2. 到站后底盘停住，RViz 的 `WristCamera` 显示 `/wrist/image_raw` 腕部实时画面（桥接默认 5 Hz 发布），同时另开一个 `rqt_image_view` 大窗口，方便放大查看；不需要时加 `image_window:=false`。
3. 在 MuJoCo 窗口右侧展开 **Control**，拖动 `arm_joint1` ~ `arm_joint6` 滑动条摆臂；滑动条直接写入执行器目标。
4. 对好画面后，在 MuJoCo 窗口按 **C** 拍照（桥接转发为 `/manual/capture_request`）。
5. 拍满三张后自动回到全零收臂位；再次按 C 开始下一轮。

```bash
# 换成另一个站点（goal 和图像目录都跟着变）
ros2 launch inspection_robot_mission manual_inspect.launch.py station:=group_b
```

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `station` | `group_a` | 从 `stations.yaml` 取该站 `goal` 导航，图像归档到 `records_dir/<station>/` |
| `nav_timeout_ms` | `120000` | 到站导航超时（毫秒） |
| `use_rviz` | `true` | 是否打开 RViz（含腕部实时画面） |
| `image_window` | `true` | 是否另开 `rqt_image_view` 大窗口显示腕部画面 |
| `viewer` | `true` | 是否打开 MuJoCo 窗口；关闭则没有滑动条和 C 键 |
| `records_dir` | `$PWD/inspection_records` | 输出目录 |

> RViz 里的 Image 面板不能单独拖出放大，所以用 `rqt_image_view` 作为独立窗口。它依赖系统 Python 的 PySide2：`manual_inspect.launch.py` 已自动切到系统 Python；单独启动时请在**没有激活 `.venv`** 的终端里运行：
>
> ```bash
> source /opt/ros/humble/setup.bash
> source install/setup.bash
> ros2 run rqt_image_view rqt_image_view /wrist/image_raw
> ```
>
> 在该窗口里可以自由缩放、最大化；桥接的 `/wrist/image_raw` 已改为 Reliable QoS，RViz 的 Best Effort 订阅仍然兼容。

每拍满一轮 3 张，会在 `records_dir/<station>/session_<wall_ms>/` 下保存三张图及各自的 yaml；同一文件夹里还有 `manual_poses_<wall_ms>.yaml`，记录站点、每张图的 `view` / `image` / `joints`。再次拍满 3 张会自动换新文件夹，互不覆盖。站点不在 `stations.yaml` 或导航失败时只记录日志并直接进入拍摄模式。也可以绕过按键直接发指令：

```bash
ros2 topic pub --once /manual/capture_request std_msgs/msg/Empty "{}"
```

### 3.5 自动查看（回放保存的位姿）

```bash
# 默认查看最新的一次记录
ros2 launch inspection_robot_mission replay_poses.launch.py

# 或指定文件
ros2 launch inspection_robot_mission replay_poses.launch.py \
  poses_file:=$PWD/inspection_records/group_a/manual_poses_1796476175269.yaml
```


| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `poses_file` | 空 | 位姿文件；留空用最新文件 |
| `dwell` | `3.0` | 每个位姿停留秒数 |
| `loop` | `false` | 是否循环回放 |
| `capture` | `false` | 是否在每个位姿重新拍照 |
| `navigate` | `true` | 是否先导航到保存的底盘位姿再摆臂 |
| `nav_timeout_ms` | `120000` | 到拍摄位置的导航超时（毫秒） |
| `use_rviz` | `true` | 是否打开 RViz |
| `viewer` | `false` | 是否打开 MuJoCo 窗口 |
| `records_dir` | `$PWD/inspection_records` | 查找位姿文件的目录 |

## 4. 分部分启动

适合调试某个环节。所有终端都要先执行第 2 节的 `source` 三条命令。启动顺序建议：桥接 → 地图/定位 → Nav2 → 任务。

### 4.1 终端 1：MuJoCo 桥接

```bash
ros2 run inspection_robot_sim inspection_bridge
```

可选参数：

- `--viewer`：同时打开 MuJoCo 窗口（Control 滑动条摆臂、按 C 拍照）
- `--duration 30`：运行 30 秒后退出
- `--scan-beams 360`、`--max-range 12.0`：二维激光配置
- `-p wrist_stream_hz:=5.0`：腕部实时图像频率，0 表示关闭
- `-p arm_max_speed:=1.0`：`/arm/set_pose` 的关节目标限速（rad/s），默认 1.0；调小更慢，0 表示不限速

发布：`/clock` `/odom` `/imu` `/scan` `/points` `/joint_states` `/wrist/image_raw` `/tf` `/tf_static`；订阅：`/cmd_vel` `/arm/joint_target`；服务：`/arm/set_pose`、`/wrist/capture`。

### 4.2 终端 2：地图服务器

```bash
ros2 run nav2_map_server map_server --ros-args \
  -p yaml_filename:=$PWD/src/inspection_robot_sim/maps/room.yaml \
  -p use_sim_time:=true
```

### 4.3 终端 3：地图服务器生命周期管理

```bash
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args \
  -p use_sim_time:=true -p autostart:=true -p node_names:="['map_server']"
```

### 4.4 终端 4：ICP 点云定位（发布 map→odom）

```bash
ros2 run inspection_robot_sim pointcloud_localizer --ros-args \
  -p use_sim_time:=true \
  -p map_file:=$PWD/src/inspection_robot_sim/maps/room_3d.npz
```

自检：`ros2 run tf2_ros tf2_echo map odom` 应输出接近零的平移/旋转；`ros2 topic echo /localization/fitness` 正常值约 0.004 m。

> 注意：定位节点发布 `map→odom`，不要再启动 AMCL，否则两个发布者会互相覆盖。

### 4.5 终端 5：Nav2 导航节点

```bash
ros2 launch nav2_bringup navigation_launch.py \
  params_file:=$PWD/src/inspection_robot_sim/config/nav2_params.yaml \
  use_sim_time:=true
```

### 4.6 终端 6（可选）：任务或覆盖

```bash
# 多站巡检（mission_node 自行生成行为树）
ros2 run inspection_robot_mission mission_node --ros-args \
  -p use_sim_time:=true -p autostart:=true \
  -p stations_file:=$PWD/src/inspection_robot_mission/config/stations.yaml \
  -p records_dir:=$PWD/inspection_records
```

```bash
# 全屋覆盖
ros2 run inspection_robot_mission coverage_driver --ros-args \
  -p use_sim_time:=true \
  -p map_yaml:=$PWD/src/inspection_robot_sim/maps/room.yaml
```

```bash
# 手动三张拍摄（桥接需要 --viewer 才能用滑动条和 C 键）
ros2 run inspection_robot_mission manual_inspect --ros-args \
  -p use_sim_time:=true -p station:=manual
```

### 4.7 RViz（可选）

```bash
rviz2 -d $PWD/src/inspection_robot_sim/config/inspection.rviz
```

项目内置的 `inspection.rviz` 已固定坐标系为 `map`，并默认叠加 `/map`、`/scan`、`/points`、`/prior_map`、`/coverage_path`；AMCL 粒子云已关闭。

## 5. 地图与记录

### 重新生成二维地图（房间布局改变后）

```bash
.venv/bin/python src/inspection_robot_sim/scripts/generate_static_map.py
```

### 重新生成先验三维点云

```bash
.venv/bin/python src/inspection_robot_sim/scripts/generate_pointcloud_map.py
```

默认输出 `src/inspection_robot_sim/maps/room_3d.npz`（间距 0.4 m 采样位姿、0.05 m 体素）。

### 巡检记录

`inspection_records/` 下按站点建子目录，每次拍照生成两个文件：

```text
group_a/
  019679999999_front.png    # 自动巡检：腕部 RGB
  019679999999_front.yaml   # 站点、视角、仿真时间、相机位姿
  session_20261205_215114_355/   # 手动拍摄：每轮一个文件夹
    010840000000_photo_1.png
    010840000000_photo_1.yaml
    013440000000_photo_2.png
    013440000000_photo_2.yaml
    015640000000_photo_3.png
    015640000000_photo_3.yaml
    manual_poses_1796478674485.yaml  # 三张图的视角、路径、关节角
group_b/
  012340000000_front.png
  012340000000_front.yaml
manifest_1796457772614.yaml # 整轮运行清单
```

文件名前缀是仿真时间（秒，去掉小数点并补零），便于排序回查。manifest 记录整轮起止时间、每站状态、每个视角的图像路径与相机位姿，以及 `missing_views` 列表；导航失败或拍照失败的视角会出现在 `missing_views` 中。

## 6. 关键话题 / 服务 / 动作

| 名称 | 类型 | 说明 |
| --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan` | 二维激光，10 Hz |
| `/points` | `sensor_msgs/PointCloud2` | 16 线点云，5 Hz，frame `lidar_link` |
| `/odom` | `nav_msgs/Odometry` | 轮式里程计，带轮速噪声与 2% 滑移的航迹推算 |
| `/wrist/image_raw` | `sensor_msgs/Image` | 腕部实时画面，默认 5 Hz，供 RViz 预览 |
| `/arm/joint_target` | `std_msgs/Float64MultiArray` | 六关节绝对目标角（手动滑动条/流程节点使用） |
| `/manual/capture_request` | `std_msgs/Empty` | 手动拍摄请求（MuJoCo 窗口按 C 时发布） |
| `/tf`, `/tf_static` | `tf2_msgs` | `map→odom→base_footprint→…→lidar_link` |
| `/cmd_vel` | `geometry_msgs/Twist` | 速度指令 |
| `/prior_map` | `sensor_msgs/PointCloud2` | 先验点云（RViz 查看） |
| `/coverage_path` | `nav_msgs/Path` | 全屋覆盖路线 |
| `/localization/fitness` | `std_msgs/Float32` | ICP 平均最近邻距离 |
| `/arm/set_pose` | `inspection_interfaces/SetArmPose` | 六关节目标角 + 超时 |
| `/wrist/capture` | `inspection_interfaces/CaptureWrist` | 拍照并返回路径与相机位姿 |
| `/inspect/three_views` | `inspection_interfaces/InspectThreeViews` | 一次调用完成三视角巡检，返回各视角结果与相机位姿 |
| `/mission/run` | `std_srvs/Trigger` | 手动触发一轮多站巡检 |
| `/navigate_to_pose` | `nav2_msgs/NavigateToPose` | Nav2 导航动作 |

## 7. 已知限制

- 导航仍是二维规划：三维点云只用于定位（`map→odom`）和局部障碍（`VoxelLayer`），不做 3D 路径规划。
- `map→odom` 由 4~5 Hz 的点云 ICP 修正，稳态误差约 0.005 m；点云被遮挡或内点不足时该帧会被拒绝。
- `/odom` 已改为轮速航迹推算（`odom_source:=wheel`，默认轮速噪声 0.05 rad/s、滑移 2%），ICP 每帧修正后稳态 fitness 仍在 0.005 m 量级；需要真值对比时可传 `odom_source:=truth`。
- 机械臂目前是 MuJoCo 位置伺服，尚未接入力矩/阻抗控制。
- 全屋覆盖只负责行驶，不拍照；巡检拍照走多站任务。
- group_a 新车位 `(1.41, -0.90)` 距 pot_a2 约 0.95 m，原地 Spin 的扫掠半径不会碰到花盆；`allow_reversing`、`use_rotate_to_heading` 仍保留，供覆盖路线在狭窄处倒车。
- `group_b` 的原地转向需要约 1.2 m 净空；若把停车点改得更贴近花盆，Spin 可能被 VoxelLayer 判碰撞，任务会记录警告后继续拍照。
- 多站任务目前是单轮执行，`/mission/run` 可在结束后再触发一轮，但不支持运行中插队或暂停。

## 8. 故障排查

| 现象 | 处理 |
| --- | --- |
| `ModuleNotFoundError: mujoco` | 忘了 `source .venv/bin/activate`，或没跑 `./install.sh` |
| `package 'inspection_robot_sim' not found` | 忘了 `source install/setup.bash`，或还没 `colcon build` |
| 没有 `map→odom` | 定位节点没起，或 `map_file` 路径不对；`ros2 run tf2_ros tf2_echo map odom` 检查 |
| 导航目标立刻“到达原地位姿” | 检查是否同时跑了两个 `inspection_bridge`；两个 `/clock` 会让 TF 来回跳 |
| 没有图形窗口 | 无桌面时用 `inspection_bridge`（不加 `--viewer`）；快照需要 EGL |
| 覆盖模式某些点总超时 | 调大 `waypoint_timeout` 或增大 `clearance`；第一轮失败的点会自动补试一次 |
| 多站任务第一站报“等待动作服务器超时” | Nav2 还没激活；`inspection_mission.launch.py` 已延迟 25 s 启动任务，机器较慢时可加大该延迟 |
| 站点到了但相机没对准 | 检查 `face_yaw` / `look_yaw`；看日志里的“底盘 yaw / joint1”，确认 Spin 是否成功、joint1 是否超限 |
