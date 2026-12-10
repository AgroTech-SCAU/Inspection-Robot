# DM-Arm 模型来源

本目录的九个 STL 来自 [SerialArm-Core 的 DM-Arm 碰撞模型](https://github.com/Kaede-Rei/SerialArm-Core/tree/0658e38697faf4bc868e7379dd191a49ea4006a6/src/robot_supports/robots/dm_arm/description/model/dm_arm/meshes/collision)，保留原始尺寸与坐标，原仓库许可证随附于 [LICENSE](LICENSE)

[arm.xml](../../mjcf/arm.xml) 按同一版本的 [URDF](https://github.com/Kaede-Rei/SerialArm-Core/blob/0658e38697faf4bc868e7379dd191a49ea4006a6/src/robot_supports/robots/dm_arm/description/model/dm_arm/urdf/dm_arm.urdf) 保留六轴关节的名称、连接位姿、轴向、限位以及各连杆惯量，仿真使用同一套轻量网格绘制和计算外部接触，双指固定在 URDF 的零位，腕部相机沿原挂点的 +X 拍摄，视场角 58°、45 g 外壳是本场景的假设参数

[arm_actuators.xml](../../mjcf/arm_actuators.xml) 提供六个独立的有界位置伺服，供仿真摆姿和拍摄使用，触柱演示由桥接层接入 SerialArm-Core 的 MIT 关节阻抗并切换到力矩输入
