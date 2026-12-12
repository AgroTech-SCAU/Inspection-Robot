# 在 AT 工作台运行巡检仿真

这个工程提供「单站巡检 · A」和「双站巡检 · A → B」两条状态流程，复用同一组动作和[站点配置](../../src/inspection_robot_mission/config/stations.yaml)，照片由 MuJoCo 腕部相机采集

## 首次启动

使用 Ubuntu 22.04、ROS 2 Humble 和支持运行附件的 AT-System-Integration，在两个仓库分别完成安装，巡检仓库的安装结束时应已构建四个 ROS 包

在 Inspection-Robot 根目录执行，修改第一行指向本机的 AT 仓库

```bash
export AT_STUDIO_ROOT=/absolute/path/to/AT-System-Integration
./install.sh
"$AT_STUDIO_ROOT/install.sh"
./integration/at/launch.sh
```

已经完成两端安装后只需最后一行，若两个仓库分放在同一上级目录下的 `Mujoco-Workspace` 与 `ROS2-Workspace`，脚本可自动定位 AT

启动脚本首次把 [robot.json](robot-profile/robot.json) 与运行环境复制到 `integration/at/local`，以后打开同一工作副本，保留编辑和记录，模板更新后如需重建，请先退出工作台并备份移走整个 `local` 目录

本例使用 ROS 域 93 和本机通信，默认无窗口渲染，需要 EGL，已在工作台托管仿真时请勿再运行原生巡检，同机同域的第二个巡检入口会被拒绝

## 从一站到两站

1. 在「机器人」确认选中「巡检机器人 · MuJoCo」，离线时可以查看任务和编排
2. 从「运行台 → 状态流程」选择「单站巡检 · A」，核对启动模块和仿真环境后勾选确认，点击「开始运行」
3. 跟随当前步骤观察准备、停靠、拍摄收臂、返航与核对记录，在运行附件切换 A 站三个视角，查看采集时间、相机位姿和六轴关节角
4. 等待单站结束，选择「双站巡检 · A → B」再次启动，验收两站各三个不同视角，检查停稳、收臂与返航分别为是
5. 在「运行记录」切回单站确认没有串入 B 站照片，结束后点击「停止工作流与子系统」，等待模块退出

运行台的「取消运行」请求停止当前流程并保留仿真，取消回执与停稳确认分开显示，停止状态未知时先检查运行详情与仿真节点，不能把取消请求当成已经收臂

## 工作流如何控制机器人

AT 启动 [inspection_at.launch.py](../../src/inspection_robot_mission/launch/inspection_at.launch.py)，检查时钟、里程计、关节数据和动作端点，五个任务独占同一整机资源，均调用 [RunStep](../../src/inspection_interfaces/action/RunStep.action) 的 `/inspection/run_step`

| 步骤 | 输入与放行条件 |
| --- | --- |
| `prepare` | 接收有序站点列表，等待定位、导航与底盘就绪，确认初始收臂，返回唯一 `run_id` |
| `dock` | 使用本轮标识和预期站点，执行预靠、停靠及朝向校正，未成功时终止流程 |
| `inspect` | 再次核对停靠位置与朝向，按站点配置依次取景，检查收臂后才允许离站 |
| `home` | 已按序访问计划站点，确认停稳与收臂后返航 |
| `finish` | 重新核对每张图片和位姿文件，写入清单，按 `complete` 选择成功或缺拍终态 |

`success` 表示当前步骤完成，`stopped` 表示停止已确认，`arm_stowed` 单独记录收臂结果，`complete` 只用于核对整轮覆盖，缺图但可安全转场时允许先返航，最终保留缺拍结果

若要调整路线，请同时修改准备步骤的 `plan`、各站点变量、状态连接和预期照片数，实际目标与视角由站点 YAML 定义，越序、跨轮和并发请求会被拒绝

每轮资料位于 `integration/at/local/records/<run_id>/`，清单记录已拍、缺拍和未执行项，图像与位姿按站点分目录保存，查看历史还需要保留 AT 安装目录中的运行状态库

## 复现验收

在 Inspection-Robot 根目录使用 AT 的 Python 环境，第一条只读取模板并通过 AT 服务检查两套流程，第二条会启动仿真，请先结束同域巡检

```bash
"$AT_STUDIO_ROOT/.install/venv/bin/python" integration/at/verify.py
"$AT_STUDIO_ROOT/.install/venv/bin/python" integration/at/verify.py --simulate single double missing cancel
```

每个参数也可单独运行，验证脚本使用独立临时工程与状态库，结束时关闭模块并清理临时记录

- `single` 和 `double` 核对实际执行顺序、轮次、停稳和返航，逐张读取预览与五项元数据
- `missing` 在本轮返航中临时移走一张正视图，预期进入缺拍终态，保留另外两张可预览的图像
- `cancel` 在取景期间取消，核对取消动作、停稳、收臂与清单，确保没有发出后续返航动作

若要单独验证机器人端，可在独立仿真环境启动外部调度入口，再使用 [step_scenario.py](../../tests/step_scenario.py)，运行前先加载该工作区的 ROS 环境
