# Inspection-Robot · 花草巡检机器人

AgroTech 协会的移动巡检仿真项目，在地砖房间内驾驶履带底盘，调整六轴机械臂，通过腕部相机观察柱旁的花盆群

**当前状态**　已跑通两站三视角巡检、收臂返航、柔顺触柱、全屋覆盖和示教回放

[开发计划](docs/plan.md) · [联调与验证记录](docs/report.md) · [开发交接](docs/context_handoff.md)

## 安装与快速开始

在仓库根目录执行，第一次安装完成后，以后只需运行第二行

```bash
./install.sh
./launch.sh
```

在 Ubuntu 上，安装脚本会检查系统 Python 的 venv 支持和图形运行库，缺少系统包时会通过 apt 安装，普通用户此时会看到 sudo 提示

Python 依赖安装在当前工作区的 `.venv/`，安装结束会加载整套场景并运行一个物理步

[依赖版本](requirements.txt)

启动后会打开 MuJoCo 原生窗口，房间内有两根截面为 10 × 10 cm 的柱，每根柱的一侧各有一个紧邻的 2×2 花盆群，直接启动源码场景无需构建 ROS 包

### 已有 MuJoCo 环境

维护者本机保留个人入口 `./scripts/kaede-rei-sim`，它使用工作区上一级的 `../.venv`，该文件只在本机存在，首次克隆的成员按上面的两行运行即可，其他已配好 MuJoCo 3.17.0 的成员可以直接指定自己的解释器

```bash
MUJOCO_PYTHON=/path/to/venv/bin/python ./launch.sh
```

`launch.sh` 优先使用显式指定的 `MUJOCO_PYTHON`，其次是工作区的 `.venv/bin/python`，最后才尝试本机已有的个人入口，要在这台机器上始终使用上一级环境，可直接执行 `./scripts/kaede-rei-sim`

## 环境要求

| 用途 | 环境 |
| --- | --- |
| 运行物理仿真 | 已验证 Ubuntu 22.04 x86_64、Python 3.10、MuJoCo 3.17.0，首次安装需能访问 Python 软件包源 |
| 打开交互窗口 | 本地图形会话和可用的 OpenGL 驱动 |
| 无窗口导出快照 | 可用的 EGL 渲染环境，默认使用 EGL，只推进物理步数可在无桌面环境运行 |
| 使用 ROS 包入口 | ROS 2 Humble、`ament_cmake`、`ament_index_python` 与 `colcon` |

## 操作与配置

在窗口右侧展开 **Control**，将 `left_drive` 和 `right_drive` 都设为 `2` rad/s 可低速前进，分别设为 `-2`、`2` 可原地左转，两侧归零停车，`arm_joint1` 至 `arm_joint6` 控制六轴目标角度，单位为 rad

```bash
./launch.sh --steps 1000
./launch.sh --steps 500 --camera wrist_rgb --snapshot outputs/wrist.ppm
./launch.sh --steps 500 --camera overview --snapshot outputs/room.ppm
```

每次启动都从初始姿态开始，第一条命令运行 2 秒仿真时间后退出，后两条分别保存腕部和房间全景的 640 × 480 RGB 图像，相对输出路径以调用命令时的当前目录为准

| 配置项 | 用途 |
| --- | --- |
| `PYTHON` | 首次运行 `install.sh` 时指定用于创建工作区虚拟环境的 Python，默认 `python3` |
| `MUJOCO_PYTHON` | 启动时直接指定已安装 MuJoCo 的 Python |
| [底盘装配](src/inspection_robot_description/mjcf/chassis.xml) | 修改 `arm_mount` 调整机械臂安装位置，履带外形来自 CAD，平地运动由差速滚轮近似 |
| [场景布局](src/inspection_robot_sim/worlds/inspection_room.xml) | 调整承重柱、花盆位置和全景相机，柱与盆体参加物理碰撞 |
| [机械臂执行器](src/inspection_robot_description/mjcf/arm_actuators.xml) | 普通仿真用 MuJoCo 位置伺服，触柱演示使用 SerialArm-Core 的 MIT 关节阻抗 |

## 启动全自主巡检

在装有 ROS 2 Humble 的机器上首次运行或更新后执行 `./install.sh`，脚本会安装依赖并构建仓库里的四个 ROS 包，随后在仓库根目录加载环境，启动一轮巡检

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
source .venv/bin/activate

ros2 launch inspection_robot_mission inspection_mission.launch.py \
  use_rviz:=true viewer:=true \
  records_dir:="$PWD/inspection_records/$(date +%Y%m%d_%H%M%S)"
```

任务节点约 35 秒后启动，依次访问 A 区和 B 区，A 区先到预对准点，再直线进站，[站点配置](src/inspection_robot_mission/config/stations.yaml)

每站停稳并确认朝向后拍摄三个腕部视角，收臂确认后才转场，最后返回起点

转向完成后按实测朝向复核，仍有偏差时最多再纠偏两次，转向失败或最终朝向超差会跳过该站

三视角服务超时或收臂无法确认时，本轮中止，底盘留在现场，检查机械臂状态后重启任务节点再运行

### 自主巡检与柔顺触柱演示

先在独立的 SerialArm-Core 仓库运行 `./install.sh --preset standalone --robot dm_arm --yes`，安装带 DM-Arm 支持的 SDK，[SerialArm-Core](https://github.com/Kaede-Rei/SerialArm-Core)

找到包含 `include/serial_arm` 和 `lib/libserial_arm_core.so` 的安装前缀，再回到巡检仓库根目录执行

```bash
SERIAL_ARM_CORE_PREFIX=/path/to/serial-arm-core-install ./install.sh
source /opt/ros/humble/setup.bash
source install/setup.bash
source .venv/bin/activate

ros2 launch inspection_robot_mission inspection_mission.launch.py \
  contact_demo:=true viewer:=true \
  records_dir:="$PWD/inspection_records/column_$(date +%Y%m%d_%H%M%S)"
```

1. **朝前扫动**　底盘停稳后，腕部相机朝机械臂前向下俯约 27°，伸臂、扫动、切换视角和收臂的运动阶段使用 `COMPLIANT`
2. **触柱退让**　MuJoCo 测到远端接触后，J1 至 J3 继续扫动，接触法向通过雅可比作用到 J4 和 J5
3. **过柱回正**　Link 4 至 Link 6、夹爪和相机外壳全部过柱至少 55 mm，且柱面法向力低于 0.2 N，才开始收回退让偏移
4. **刚性对位并拍摄**　扫动完成、腕部偏移和实际关节误差进入切换范围后，切到 `RIGID` 收掉残差，A 区第一张直接使用回正后的朝前姿态

固定斜俯视窗口显示六轴跟踪误差、柱面法向力、相机俯仰与偏航，以及整腕越过柱边的余量，增益配置与切换条件见[柔顺控制验证](docs/report.md#柔顺控制与本轮验证)

### 照片与回放记录

| 文件 | 说明 |
| --- | --- |
| `group_a/`、`group_b/` | 每站三张腕部 PNG 及对应 YAML，YAML 记录仿真时间、`sim_world` 相机位姿和六个关节角 |
| `manifest_*.yaml` | 整轮清单，确认 `return_home: true`、`missing_views: []` 以及照片路径 |
| `arm_contact.csv` | 开启柔顺演示后生成，记录控制模式、六轴参考角和实测角、接触力、接触点及腕部越柱余量 |

以上文件写入启动时传入的 `records_dir`

本轮还从实跑数据导出了固定视角柔顺片段和全流程 MP4，连同六张原图保存在本地 `outputs/column-demo/hardware-compliance/Inspection-Robot-Simulation.zip`，[回放对应的实跑记录](docs/report.md#回放与原图)

### 其他启动方式

| 操作 | 启动命令 |
| --- | --- |
| 只导航，由操作者指定目标 | `ros2 launch inspection_robot_sim inspection_nav.launch.py use_rviz:=true viewer:=true` |
| 全屋覆盖行驶 | `ros2 launch inspection_robot_mission coverage.launch.py use_rviz:=true viewer:=true` |
| 到站后手动示教，按 C 拍照 | `ros2 launch inspection_robot_mission manual_inspect.launch.py` |
| 回放最近一次示教 | `ros2 launch inspection_robot_mission replay_poses.launch.py` |

每次只启动一个 ROS 仿真入口，避免多个桥接节点同时发布 `/clock` 和 TF，远程终端可省略 RViz 和 MuJoCo 窗口参数

## 目录与文档

```text
Inspection-Robot/
├── install.sh                     # 成员安装入口
├── launch.sh                      # 公共启动入口
├── requirements.txt               # 仿真运行依赖
├── src/
│   ├── inspection_robot_description/  # 整车 MJCF、执行器与网格
│   ├── inspection_robot_sim/          # 场景、仿真桥接、地图与导航
│   ├── inspection_interfaces/        # 巡检、摆臂与拍照服务
│   └── inspection_robot_mission/      # 多站巡检、覆盖与示教
├── docs/                          # 开发计划、验证记录与开发交接
├── .github/                       # 协作指南、Issue、PR 与 main 保护规则模板
├── .githooks/                     # 本地 Git 提醒
└── setup-scripts/                 # 可选 Git 设置
```

`build/`、`install/`、`log/` 为 colcon 生成目录，`outputs/` 保存预览，本项目的底盘与 DM-Arm 资产均保留上游来源和建模说明，[底盘资产](src/inspection_robot_description/meshes/chassis/README.md) · [机械臂资产及许可证](src/inspection_robot_description/meshes/arm/README.md)

## 常见问题

**新克隆的仓库提示找不到运行环境**　先运行根目录的 `./install.sh`，已有可用环境时，也可设置 `MUJOCO_PYTHON` 后直接启动

**触柱演示提示需要 SerialArm-Core**　检查 SDK 前缀下的头文件和动态库，再用 `SERIAL_ARM_CORE_PREFIX` 重新运行 `./install.sh`，执行启动前重新加载工作区环境

**远程终端无法打开图形窗口**　使用 `./launch.sh --steps 1000` 检查模型与动力学，需要图像时使用 `--snapshot` 并确保系统提供 EGL，在使用 Mesa 的 Ubuntu 机器上，相关运行库为 `libgl1`、`libegl1`、`libgl1-mesa-dri`

## 参与开发、版本与维护

项目按协会流程协作，在 Issue 中认领任务，从任务分支提交变更，向 `main` 发起 PR，可按需运行 `bash setup-scripts/setup-git.sh` 开启本地 Git 提醒，首次在 GitHub 建库时，由管理员设置默认分支、开启 Issues，并按仓库条件导入保护规则，[协作指南](.github/CONTRIBUTING.md) · [分支保护说明](.github/rulesets/README.md) · [协会仓库模板](https://github.com/AgroTech-SCAU/AgroTech-Repository-Template)

稳定版使用 Git Tag 和 GitHub Release 发布，当前 ROS 包维护者为 [Kaede-Rei](https://github.com/Kaede-Rei)
