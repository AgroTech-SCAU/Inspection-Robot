# 履带底盘模型

车身与 MID360 网格源自 [Aldoubt/agt_chassis_description](https://github.com/Aldoubt/agt_chassis_description/tree/75b838ce9af0d8da7c403d6683b34f4e4268f687)。模型尺寸单位为米，车身与传感器使用上游的 CAD 局部坐标系。

| 本项目 | 上游 STL | 处理 |
| --- | --- | --- |
| `chassis.stl`、`tracks.stl` | [chassis_cad.stl](https://github.com/Aldoubt/agt_chassis_description/blob/75b838ce9af0d8da7c403d6683b34f4e4268f687/meshes/chassis_cad.stl) | 按连通零件分组着色，将车身和行走机构分别减面到 16,000 和 26,000 个三角形 |
| `mid360.stl` | [mid360_cad.stl](https://github.com/Aldoubt/agt_chassis_description/blob/75b838ce9af0d8da7c403d6683b34f4e4268f687/meshes/mid360_cad.stl) | 保留安装坐标，减面到 3,998 个三角形 |

[上游安装参数](https://github.com/Aldoubt/agt_chassis_description/blob/75b838ce9af0d8da7c403d6683b34f4e4268f687/config/field_acceptance.yaml)决定车身、CAD 和雷达的相对位置。[本项目底盘 MJCF](../../mjcf/chassis.xml) 在 CAD 平台顶面设置机械臂安装位，静置时距地约 0.824 m。该位置是巡检仿真的布置尺寸。MJCF 增加了四根平台立柱与雷达支撑条，将 CAD 中分离的车身、平台和传感器安装件连为一体。

底盘以两个半径 0.11 m、中心距 0.64 m 的驱动滚轮及前后低摩擦支点模拟平地差速运动。履带网格用于显示，由滚轮和简化几何承担接触求解。左右驱动输入为轮轴角速度，单位是 rad/s，两侧等速为正时沿车体 +X 行驶。
