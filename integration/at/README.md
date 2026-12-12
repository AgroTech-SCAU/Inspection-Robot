# 在 AT 工作台运行巡检仿真

这个工程提供「单站巡检 · A」和「双站巡检 · A → B」两条巡检路线，状态机只管理运行结果，行为树组织动作顺序，两条路线复用同一组动作和[站点配置](../../src/inspection_robot_mission/config/stations.yaml)，照片由 MuJoCo 腕部相机采集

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

启动脚本首次把 [robot.json](robot-profile/robot.json) 与运行环境复制到 `integration/at/local`，以后打开同一工作副本，保留编辑和记录，已有旧版工程时，退出工作台，运行 `python3 integration/at/upgrade.py` 迁移原版两条状态流程，工具会先备份 `robot.json` 并保留已有环境和照片，发现手动编辑过的流程或同名行为树时停止，避免覆盖

本例使用 ROS 域 93 和本机通信，默认无窗口渲染，需要 EGL，已在工作台托管仿真时请勿再运行原生巡检，同机同域的第二个巡检入口会被拒绝

## 从一站到两站

1. 在「机器人」确认选中「巡检机器人 · MuJoCo」，离线时可以查看任务和编排
2. 从「运行台 → 状态流程」选择「单站巡检 · A」，核对启动模块和仿真环境后勾选确认，点击「开始运行」
3. 在运行对照区打开行为树，跟随当前节点观察准备、停靠、拍摄收臂、返航与核对记录，在运行附件切换 A 站三个视角，查看采集时间、相机位姿和六轴关节角
4. 等待单站结束，选择「双站巡检 · A → B」再次启动，验收两站各三个不同视角，检查停稳、收臂与返航分别为是
5. 在「运行记录」切回单站确认没有串入 B 站照片，结束后点击「停止工作流与子系统」，等待模块退出

运行台的「取消运行」请求停止当前流程并保留仿真，取消回执与停稳确认分开显示，停止状态未知时先检查运行详情与仿真节点，不能把取消请求当成已经收臂

如果在两个动作之间取消，或自定义行为树在条件检查处提前退出，仿真节点可能仍在等待上一轮的后续步骤，若再次启动时 `prepare` 被拒绝，先在运行台选择「停止工作流与子系统」，确认子系统已停止后再开始新一轮巡检

## 状态机与行为树如何分工

在「流程编排 → 状态编排」打开双站巡检，只有「正常运行」引用一个持续行为，启动时 AT 将该行为树和 ROS 任务冻结成本轮执行定义，完成后按根树输出 `complete` 进入「巡检完成」或「返航后缺拍」，行为失败转入「巡检故障」

在「流程编排 → 行为树」打开同名路线，`Main` 使用顺序节点执行准备、站点作业、返航和核对归档，单站调用一次 `Station`，双站用不同参数连续调用两次，两处使用同一份子树定义，打开 A 站或 B 站可查看各自传入的 `station`，两者都从黑板接收本轮 `run_id`

| 层级 | 负责的事情 |
| --- | --- |
| 状态机 | 统一管理正常运行和三种终态，取消由运行台处理 |
| 主树 `Main` | 创建轮次、按顺序调用站点子树、返航、核验并导出本轮结果 |
| 子树 `Station` | 停靠、三视角拍摄，然后用 `IsTrue` 检查 `arm_stowed`，未确认收臂便不会进入下一站或返航 |
| ROS 任务库 | 将五种动作绑定到各自的输入、输出、资源和停止条件 |

流程历史按本轮行为树调用查找 ROS 回执，取消或失败时不会伪造根树成功输出，已有的本轮清单仍可用于附件回读

## 任务与机器人接口

AT 启动 [inspection_at.launch.py](../../src/inspection_robot_mission/launch/inspection_at.launch.py)，检查时钟、里程计、关节数据和动作端点，五个任务独占同一整机资源，均调用 [RunStep](../../src/inspection_interfaces/action/RunStep.action) 的 `/inspection/run_step`

| 步骤 | 输入与放行条件 |
| --- | --- |
| `prepare` | 接收有序站点列表，等待定位、导航与底盘就绪，确认初始收臂，返回唯一 `run_id` |
| `dock` | 使用本轮标识和预期站点，执行预靠、停靠及朝向校正，未成功时终止流程 |
| `inspect` | 再次核对停靠位置与朝向，按站点配置依次取景，检查收臂后才允许离站 |
| `home` | 已按序访问计划站点，确认停稳与收臂后返航 |
| `finish` | 重新核对每张图片和位姿文件，写入清单，输出 `complete` 供状态机判定 |

`success` 表示当前步骤完成，`stopped` 表示停止已确认，`arm_stowed` 单独记录收臂结果，`complete` 只用于核对整轮覆盖，缺图但可安全转场时允许先返航，最终保留缺拍结果

若要调整路线，在主树中同步修改准备节点的 `stations` 列表、站点子树调用顺序及其 `station` 入参，更新运行摘要的预期照片数，状态机无需增加导航或拍摄状态，实际目标与视角由站点 YAML 定义，越序、跨轮和并发请求会被拒绝

每轮资料位于 `integration/at/local/records/<run_id>/`，清单记录已拍、缺拍和未执行项，图像与位姿按站点分目录保存，查看历史还需要保留 AT 安装目录中的运行状态库

## 复现验收

在 Inspection-Robot 根目录使用 AT 的 Python 环境，第一条只在临时副本中校验两套状态机、行为树、五个 ROS 任务及部署计划，第二条会启动仿真，请先结束同域巡检

```bash
"$AT_STUDIO_ROOT/.install/venv/bin/python" integration/at/verify.py
"$AT_STUDIO_ROOT/.install/venv/bin/python" integration/at/verify.py --simulate single double missing cancel
```

每个参数也可单独运行，验证脚本使用独立临时工程与状态库，结束时关闭模块并清理临时记录

- `single` 和 `double` 核对行为树实例、每站收臂检查、实际执行顺序、轮次、停稳和返航，逐张读取预览与五项元数据
- `missing` 在本轮返航中临时移走一张正视图，预期进入缺拍终态，保留另外两张可预览的图像
- `cancel` 在取景期间取消，核对取消动作、停稳、收臂与清单，确保没有发出后续返航动作

若要单独验证机器人端，可在独立仿真环境启动外部调度入口，再使用 [step_scenario.py](../../tests/step_scenario.py)，运行前先加载该工作区的 ROS 环境
