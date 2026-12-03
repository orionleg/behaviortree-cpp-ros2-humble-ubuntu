# BehaviorTree.CPP 与 ROS 2 Humble 导航组件

这是从 ROS 2 工作区中单独整理的源码快照，不是整机镜像。保留了选中包在原工作区中的相对路径，以及各包的许可证、版权声明和测试源码。

| 目录 | 内容 |
| --- | --- |
| `behaviortree-cpp-ros2-humble-ubuntu/2/btcpp_check` | 通用 BehaviorTree.CPP 库、示例和测试 |
| `behaviortree-cpp-ros2-humble-ubuntu/2/bt_fork` | BehaviorTree.CPP 的 ROS 2 封装、消息接口与示例 |
| `behaviortree-cpp-ros2-humble-ubuntu/2/geometry2` | ROS 2 坐标变换与 tf2 工具 |
| `src/pb2025_sentry_nav` | 用于 Nav2 路径规划、避障和路径跟踪的插件；点云转换、里程计、重定位和地形分析包 |
| `src/sdformat_tools` | SDFormat 模型处理工具 |

在装有 ROS 2 Humble 和 `colcon` 的环境中，可在仓库根目录运行 `colcon list --base-paths behaviortree-cpp-ros2-humble-ubuntu/2 src` 查看包名。依赖以各包的 `package.xml`、CMake 配置和上游说明为准；例如 `point_lio` 需要单独提供 `livox_ros_driver2`。

本快照不含整机控制与部署、构建或安装产物、运行日志、实采点云和工作区压缩包。部分上游集成测试引用完整工作区中的配置，不属于这个快照的独立测试。这里不声明整机、仿真或实车已经通过验证。
