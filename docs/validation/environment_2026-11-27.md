# 迁移环境记录（2026-11-27）

- 工作分支：`bimanual_ros2`
- 基线提交：`4e0015d62eafef83796412c6c827f545ef38a633`
- 目标系统：Ubuntu 24.04.3 / ROS 2 Jazzy
- 已确认 Debian 元包：`ros-jazzy-desktop 0.11.0-1noble.20261105.164848`
- `robot_state_publisher`：`3.3.4-1noble.20261105.103958`
- 已发现基础构建/运行包：ament、rclcpp、pluginlib、xacro、trajectory_msgs。
- 初次未发现：ros2_control/hardware_interface/controller_manager、ROS 2 controllers、MoveIt 2、完整 Gazebo ROS 集成。
- 实施中经用户授权安装：`ros-jazzy-xacro 2.1.1`、`ros-jazzy-ros2-control 4.50.0`、`ros-jazzy-ros2-controllers 4.43.1` 及其依赖。
- 仍未安装/核实：MoveIt 2、完整 Gazebo ROS 集成。

初次执行 `colcon list` 时，工作区根目录不可写导致 colcon 无法创建默认 `log/`。设置 `COLCON_LOG_PATH=/tmp/yumi-colcon-log` 后成功盘点，发现原有 9 个包全部为 `ros.catkin`：

1. gazebo_mimic
2. yumi_cameras
3. yumi_control
4. yumi_description
5. yumi_hw
6. yumi_launch
7. yumi_moveit_config
8. yumi_support
9. yumi_test_controllers

这份记录只描述当前环境，不表示缺失依赖已安装，也不表示对应功能已验证。
