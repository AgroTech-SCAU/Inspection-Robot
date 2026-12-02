# Inspection-Robot · 花草巡检机器人

AgroTech 协会的移动巡检仿真项目。在地砖房间内驾驶履带底盘，调整六轴机械臂，通过腕部相机观察柱旁的花盆群

**当前状态**　开发中。两个 ROS 包的版本为 `0.1.0`，尚无稳定发行版。[开发计划](docs/plan.md)

## 安装与快速开始

在仓库根目录执行。第一次安装完成后，以后只需运行第二行

```bash
./install.sh
./launch.sh
```

在 Ubuntu 上，安装脚本会检查系统 Python 的 venv 支持和图形运行库。缺少系统包时通过 apt 安装，普通用户此时会看到 sudo 提示。Python 依赖安装在**当前工作区**的 `.venv/`，MuJoCo 版本固定在 [requirements.txt](requirements.txt)。安装结束会加载整套场景并运行一个物理步

启动后会打开 MuJoCo 原生窗口。房间内有两根截面为 10 × 10 cm 的柱，旁边分别摆放五盆和四盆植物。直接启动源码场景无需构建 ROS 包

### 已有 MuJoCo 环境

维护者本机保留个人入口 `./scripts/kaede-rei-sim`，它使用工作区上一级的 `../.venv`。该文件只在本机存在，首次克隆的成员按上面的两行运行即可。其他已配好 MuJoCo 3.17.0 的成员可以直接指定自己的解释器

```bash
MUJOCO_PYTHON=/path/to/venv/bin/python ./launch.sh
```

`launch.sh` 优先使用显式指定的 `MUJOCO_PYTHON`，其次是工作区的 `.venv/bin/python`，最后才尝试本机已有的个人入口。要在这台机器上始终使用上一级环境，可直接执行 `./scripts/kaede-rei-sim`

## 环境要求

| 用途 | 环境 |
| --- | --- |
| 运行物理仿真 | 已验证 Ubuntu 22.04 x86_64、Python 3.10、MuJoCo 3.17.0。首次安装需能访问 Python 软件包源 |
| 打开交互窗口 | 本地图形会话和可用的 OpenGL 驱动 |
| 无窗口导出快照 | 可用的 EGL 渲染环境，默认使用 EGL。只推进物理步数可在无桌面环境运行 |
| 使用 ROS 包入口 | ROS 2 Humble、`ament_cmake`、`ament_index_python` 与 `colcon` |

## 操作与配置

在窗口右侧展开 **Control**。将 `left_drive` 和 `right_drive` 都设为 `2` rad/s 可低速前进，分别设为 `-2`、`2` 可原地左转，两侧归零停车。`arm_joint1` 至 `arm_joint6` 控制六轴目标角度，单位为 rad

```bash
./launch.sh --steps 1000
./launch.sh --steps 500 --camera wrist_rgb --snapshot outputs/wrist.ppm
./launch.sh --steps 500 --camera overview --snapshot outputs/room.ppm
```

每次启动都从初始姿态开始。第一条命令运行 2 秒仿真时间后退出，后两条分别保存腕部和房间全景的 640 × 480 RGB 图像。相对输出路径以调用命令时的当前目录为准

| 配置项 | 用途 |
| --- | --- |
| `PYTHON` | 首次运行 `install.sh` 时指定用于创建工作区虚拟环境的 Python，默认 `python3` |
| `MUJOCO_PYTHON` | 启动时直接指定已安装 MuJoCo 的 Python |
| [底盘装配](src/inspection_robot_description/mjcf/chassis.xml) | 修改 `arm_mount` 调整机械臂安装位置。履带外形来自 CAD，平地运动由差速滚轮近似 |
| [场景布局](src/inspection_robot_sim/worlds/inspection_room.xml) | 调整承重柱、花盆位置和全景相机。柱与盆体参加物理碰撞 |
| [机械臂执行器](src/inspection_robot_description/mjcf/arm_actuators.xml) | 当前六轴使用 MuJoCo 位置伺服。SerialArm-Core 的 MIT 阻抗控制安排在后续阶段 |

## 构建 ROS 2 包（可选）

先完成 `./install.sh`。在已安装 ROS 2 Humble 的终端里，用系统 Python 构建，再激活项目虚拟环境启动。两种入口加载同一台机器人和同一间房间

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src
source install/setup.bash
source .venv/bin/activate
ros2 run inspection_robot_sim inspection_sim --steps 1000
```

## 目录与文档

```text
Inspection-Robot/
├── install.sh                     # 成员安装入口
├── launch.sh                      # 公共启动入口
├── requirements.txt               # 仿真运行依赖
├── src/
│   ├── inspection_robot_description/  # 整车 MJCF、执行器与网格
│   └── inspection_robot_sim/          # 房间、盆栽、启动程序与相机渲染
├── docs/plan.md                   # 已完成工作、下一阶段及验收条件
├── .github/                       # 协作指南、Issue、PR 与 main 保护规则模板
├── .githooks/                     # 本地 Git 提醒
└── setup-scripts/                 # 可选 Git 设置
```

`build/`、`install/`、`log/` 为 colcon 生成目录，`outputs/` 保存预览。本项目的底盘与 DM-Arm 资产均保留上游来源和建模说明。[底盘资产](src/inspection_robot_description/meshes/chassis/README.md) · [机械臂资产及许可证](src/inspection_robot_description/meshes/arm/README.md)

## 常见问题

**新克隆的仓库提示找不到运行环境**　先运行根目录的 `./install.sh`。已有可用环境时，也可设置 `MUJOCO_PYTHON` 后直接启动

**远程终端无法打开图形窗口**　使用 `./launch.sh --steps 1000` 检查模型与动力学。需要图像时使用 `--snapshot` 并确保系统提供 EGL。在使用 Mesa 的 Ubuntu 机器上，相关运行库为 `libgl1`、`libegl1`、`libgl1-mesa-dri`

## 参与开发、版本与维护

项目按协会流程协作。在 Issue 中认领任务，从任务分支提交变更，向 `main` 发起 PR。可按需运行 `bash setup-scripts/setup-git.sh` 开启本地 Git 提醒。首次在 GitHub 建库时，由管理员设置默认分支、开启 Issues，并按仓库条件导入保护规则。[协作指南](.github/CONTRIBUTING.md) · [分支保护说明](.github/rulesets/README.md) · [协会仓库模板](https://github.com/AgroTech-SCAU/AgroTech-Repository-Template)

稳定版使用 Git Tag 和 GitHub Release 发布。当前 ROS 包维护者为 [Kaede-Rei](https://github.com/Kaede-Rei)
