# AMR + Kinova Gen3 七轴仿真

这个可选包组合重载仿真底盘、Kinova Gen3 七轴和 Robotiq 2F-85。底盘采用约
0.80 × 0.67 m 的外廓、0.58 m 轮距和 40 kg 车体。前部机械臂安装面高 0.48 m，后部托盘面高 0.454 m。
这些是仿真设计值。第三方网格由各自的 description 包提供，`descriptions.repos`
固定了上游版本。底盘、机械臂和夹爪共享一个 Gazebo controller manager。

一键启动 Gen3 时会接入本包的 Nav2 覆盖参数，包括矩形碰撞轮廓和较低的速度、
加速度上限。Gen3 使用 Smac State Lattice 和差速运动基元规划前进及倒车段。
Regulated Pure Pursuit 跟踪规划的行驶方向，
进展检测同时考虑车身转角和位移。行驶时按机械臂收拢在底盘外廓内建模；伸臂作业
与车体行驶互锁尚未接入。
原车和四轴仿真选项使用各自原有的底盘和参数。

## 安装可选模型

在 ROS 2 Jazzy 工作空间 `robot_client/ros2_ws` 中执行。以下命令需要
`vcs`（Ubuntu 包 `python3-vcstool`）、`joint_trajectory_controller` 和
`gripper_controllers`。先构建已有的 `wheeled_simulation`。

```bash
source /opt/ros/jazzy/setup.bash
gen3_sources="${XDG_DATA_HOME:-$HOME/.local/share}/robot_system/gen3"
mkdir -p "$gen3_sources"
vcs import "$gen3_sources" < src/robots/wheeled/wheeled_gen3_simulation/descriptions.repos
source install/setup.bash
colcon build --base-paths \
  "$gen3_sources/ros2_kortex/kortex_description" \
  "$gen3_sources/ros2_robotiq_gripper/robotiq_description" \
  src/robots/wheeled/wheeled_gen3_simulation \
  --packages-select kortex_description robotiq_description wheeled_gen3_simulation
```

从仓库根目录运行：

```bash
SIM_WITH_ARM=gen3 ./robot_client/ros2_ws/src/simulation/scripts/start_simulation.sh
```

`SIM_WITH_ARM=true` 仍选四轴样车，省略变量则选原底盘。切换车型前先结束旧仿真。
七轴动作接口为 `/gen3_arm_controller/follow_joint_trajectory`，夹爪接口为
`/gen3_gripper_controller/gripper_cmd`。这些接口用于仿真关节运动验证。

## B 架视觉对接与抓取

默认 Gen3 导航启动时会启动 AprilTag 检测器和 Nav2 Docking Server。B 架正面
使用 0.20 m 的 `tag36h11` 标签 12。检测器从现有 RGB 相机读取图像和内参，
在 `/rack_b/dock_pose` 发布里程计坐标系下的停车位姿。对接时保持货架碰撞检查。
检测超时或最后的相对位姿超限时，任务会在抓取前失败。

启动 MoveIt 和一个 `task_executor` 后，从工作空间环境派单：

```bash
ros2 service call /robot/tasks/submit robot_interfaces/srv/SubmitTask \
  '{task_id: pick-tag-001, task_type: navigate_and_pick, x: -1.399, y: 4.10, yaw: 1.570796, pick_target_id: rack_b_l01_c02}'
```

请求里的位姿是 Nav2 的接近点。任务通过 `/robot/tasks/status` 依次报告
`NAVIGATING`、`DOCKING` 和 `PICKING`。当前视觉对接站点为 `rack_b_pick`。
