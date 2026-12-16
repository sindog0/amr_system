# AMR + Kinova Gen3 七轴仿真

这个可选包组合重载仿真底盘、Kinova Gen3 七轴和 Robotiq 2F-85。底盘采用约
0.80 × 0.67 m 的外廓、0.58 m 轮距和 40 kg 车体。前部机械臂安装面高 0.48 m，后部托盘面高 0.454 m。
这些是仿真设计值。第三方网格由各自的 description 包提供，`descriptions.repos`
固定了上游版本。底盘、机械臂和夹爪共享一个 Gazebo controller manager。

一键启动脚本通过 `robot_model:=wheeled_gen3` 选择 [Gen3 导航目录](../../robots/wheeled/wheeled_navigation/config/wheeled_gen3/)。
导航和定位分别读取 `nav2_params.yaml` 和 `amcl.yaml`，速度平滑器单独读取 `velocity_smoother.yaml`。
调整局部膨胀层的 `cost_scaling_factor` 时，请同步修改 RPP 的 `inflation_cost_scaling_factor`。
修改后重新构建 `wheeled_navigation` 并重启仿真。

Gen3 使用 Smac State Lattice 规划正向路线，Regulated Pure Pursuit 负责跟踪。
Rotation Shim 在起步方向偏差超过 45° 时先转向，并在终点对齐。旋转速度斜坡
基于上一条指令计算，保留速度平滑与碰撞检查。恢复行为仍可后退。
若场景必须倒车入位，需同时检查规划器的 `allow_reverse_expansion`、
RPP 的 `allow_reversing` 和起步对齐策略。

进展检测同时考虑车身转角和位移。行驶时按机械臂收拢在底盘外廓内建模；伸臂作业
与车体行驶互锁尚未接入。
原车和四轴仿真选项使用各自原有的底盘和参数。

## 安装可选模型

在 ROS 2 Jazzy 工作空间 `robot_client/ros2_ws` 中执行。以下命令需要
`vcs`（Ubuntu 包 `python3-vcstool`）、`joint_trajectory_controller` 和
`gripper_controllers`。先构建已有的 `wheeled_gazebo`。

```bash
source /opt/ros/jazzy/setup.bash
gen3_sources="${XDG_DATA_HOME:-$HOME/.local/share}/robot_system/gen3"
mkdir -p "$gen3_sources"
vcs import "$gen3_sources" < src/simulation/wheeled_gen3_gazebo/descriptions.repos
source install/setup.bash
colcon build --base-paths \
  "$gen3_sources/ros2_kortex/kortex_description" \
  "$gen3_sources/ros2_robotiq_gripper/robotiq_description" \
  src \
  --packages-up-to kortex_description robotiq_description robot_bringup robot_task_client robot_agent wheeled_navigation
source install/setup.bash
```

从仓库根目录运行：

```bash
SIM_WITH_ARM=gen3 ./robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_simulation.sh
```

`SIM_WITH_ARM=true` 仍选四轴样车，省略变量则选原底盘。切换车型前先结束旧仿真。
七轴动作接口为 `/gen3_arm_controller/follow_joint_trajectory`，夹爪接口为
`/gen3_gripper_controller/gripper_cmd`。这些接口用于仿真关节运动验证。

### 仿真夹爪接触模型

[Gen3 启动文件](launch/wheeled_gen3_gazebo.launch.py) 在展开 Xacro 后为左右指尖分别生成
夹持面和指根两个碰撞盒，保留原有视觉模型、惯量及关节。接触面位于指尖局部坐标
`x = ±25.26 mm`，尺寸适用于当前固定版本的 Robotiq 2F-85。单独展开原始 Xacro
仍会得到厂商的网格碰撞模型。升级夹爪后需重新核对指尖尺寸及纸箱抓取效果。

[控制器配置](config/controllers.yaml) 允许关节速度低于 0.001 rad/s 持续 0.5 秒后返回停滞状态。
B 架任务还会通过纸箱实际离架高度和回撤位移验证抓取结果。

## 模块分工

下表中的目录相对于 `ros2_ws/src`。一键脚本负责启动顺序和就绪检查。

| 目录 | 职责 |
| --- | --- |
| `bringup/robot_bringup` | `gen3_tasks.launch.py` 组合对接、MoveIt、仿真抓取服务和任务执行器。RMS 模式由 telemetry 启动任务执行器，避免重复启动 |
| `services/robot_task_client` | 派单、导航客户端、独立抓取演示。旧的 `task_executor` 命令转发到新包 |
| `services/robot_task_executor` | 处理任务提交和取消，协调 Nav2、对接、抓取并发布任务状态 |
| `perception/robot_tag_detection` | 前置 RGB 相机的 AprilTag 检测和对接位姿计算 |
| `perception/robot_pose_estimation` | 腕部点云的纸箱几何定位 |
| `manipulation/robot_manipulation` | MoveIt 规划、机械臂轨迹、夹爪控制和抓取步骤 |
| `simulation/robot_sim_evaluation` | 货架碰撞场景、Gazebo 位姿读取、仿真抓取目标生成和离架验证 |

任务执行器通过 `/robot/manipulation/pick` 调用 `robot_interfaces/action/PickAtDock`。
服务端收到物料编号后检查底盘稳定性和抓取范围，反馈 `ready_to_pick` 后任务进入
`PICKING`。当前仿真服务只支持 `rack_b_l01_c02`，目标仍取自 Gazebo。
后续接入视觉抓取时，保留此 Action 接口并替换服务端，避免两个服务端同时运行。

## 多货位视觉对接与抓取

默认 Gen3 导航启动时会启动 AprilTag 检测器和 Nav2 Docking Server。每列正面使用独立的 0.15 m `tag36h11` 标签。A、B、C 架从左至右分别使用 8–10、11–13、14–16。检测器从现有 RGB 相机读取图像和内参，
在 `/rack_b/dock_pose` 发布里程计坐标系下的停车位姿。对接时保持货架碰撞检查。
检测超时或最后的相对位姿超限时，任务会在抓取前失败。

一键脚本也会启动无界面的 MoveIt 和派单节点。看到「Gen3 抓取已就绪」后，在另一个已加载工作空间的终端派单：

```bash
ros2 run robot_task_client dispatch_pick
```

也可通过服务指定任务编号和接近点：

```bash
ros2 service call /robot/tasks/submit robot_interfaces/srv/SubmitTask \
  '{task_id: pick-tag-001, task_type: navigate_and_pick, x: -1.399, y: 4.10, yaw: 1.570796, pick_target_id: rack_b_l01_c02}'
```

请求里的位姿是 Nav2 的接近点。任务通过 `/robot/tasks/status` 依次报告
`NAVIGATING`、`DOCKING` 和 `PICKING`。对接站点按列命名，例如 `rack_b_c02`。

### 腕部点云定位

Gen3 仿真自动启动 `carton_localizer`。对接后保持收拢观察姿态，用
`ros2 topic echo /perception/cartons --once` 查看当前候选。节点按点云时间戳变换到
`base_footprint`，裁掉货架层板，按 XY 网格聚类，用 RANSAC 拟合直立纸箱正面，
按已知深度推算中心。位姿 +X 指向箱内，+Z 朝上。默认针对 B 架第一层，
参数 `roi_min`、`roi_max` 和 `carton_width_depth_height` 单位为米。
目标尺寸为 55 × 90 × 70 mm，要求正面和上边缘可见，偏航小于 45°。

`/perception/cartons` 为 PoseArray，空数组表示当前帧无匹配。
仅有一个候选时另发 `/perception/carton_pose`（PoseStamped）。
无点云或缺少同步 TF 时不发布，使用时需检查时间戳。该节点不识别物料编号，
第三阶段视觉模式使用稳定后的纸箱位姿。

### 多帧定位与误差评估

[定位参数](../../perception/robot_pose_estimation/config/perception.yaml) 由 Gen3 启动文件加载。
连续 5 帧各有一个候选，任意两帧中心距离不超过 5 mm、偏航差不超过 3° 时，
节点向 `/perception/carton_pose_stable` 发布中心均值和偏航圆均值，时间戳取最新点云。
帧间隔超过 0.25 秒、空帧或多目标会中断累积。使用者需检查消息年龄不超过 0.5 秒。
仿真桥和订阅端对点云使用可靠传输。单独运行节点时默认使用传感器 QoS。

在已构建并加载工作空间的终端中，让仿真车直接停在 B 架前。先关闭其他仿真实例。
从仓库根目录运行以下命令，无需派单。

```bash
SIM_WITH_ARM=gen3 ./robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_simulation.sh \
  camera_rtsp:=false spawn_x:=-1.399 spawn_y:=4.60 spawn_yaw:=1.570796
```

另开终端加载同一工作空间，保持底盘和机械臂静止。

```bash
source robot_client/ros2_ws/install/setup.bash
ros2 topic echo /perception/carton_pose_stable --once
ros2 run robot_sim_evaluation carton_pose_eval
```

评估节点单独读取 Gazebo 的底盘和纸箱位姿，选用与点云相差不超过 20 ms 的真值，
转到车体坐标系后比较纸箱中心和朝向。当前 B 架模型沿 +Y 方向表示深度。
默认对 `rack_b_l01_c02` 采集 10 个稳定输出，以三维距离和偏航误差的最大值判定。
退出码 0 表示通过，1 表示超过阈值，2 表示配置异常或连续 5 秒没有匹配样本。
可用 `--ros-args -p samples:=20 -p timeout_s:=10.0` 改变评估样本量和等待时间。
评估程序不会把真值发布回定位节点。

静态仿真回归记录，位移相对纸箱原位，坐标轴取 Gazebo 世界系。

| X / Y 位移 (mm) | 偏转 | 最大位置误差 | 最大偏航误差 |
|---|---:|---:|---:|
| 0 / 0 | 0° | 0.497 mm | 0.045° |
| −30 / +30 | +10° | 0.474 mm | 0.076° |
| +30 / −30 | −10° | 0.419 mm | 0.031° |

各组包含 10 个滑动窗口输出，窗口之间有重叠。这些数据仅代表当前模型、视角及静止条件。

## 第二阶段 · 视觉抓取预览

在仓库根目录运行。先关闭旧仿真。该模式让机器人在 B 架前出生，自动启动视觉、独立规划节点和 RViz，无需 Nav2、派单或抓取服务。

```bash
SIM_WITH_ARM=gen3_preview ./robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_simulation.sh
```

RViz 出现绿色纸箱和灰色货架后，在另一个终端运行以下命令。每次调用只规划一次。

```bash
source robot_client/ros2_ws/install/setup.bash
ros2 service call /grasp_preview/plan std_srvs/srv/Trigger '{}'
```

如果已通过常规 Gen3 一键脚本启动仿真且机器人已对接，可在加载工作空间后单独运行
`ros2 launch robot_bringup grasp_preview.launch.py`。保持底盘静止，勿同时派单。

- `/rack_b/reference_pose` 是前置相机检测到的标签 12 在地面的投影，+X 向架内。它和停车目标相差 0.74 m。
- `/grasp_preview/targets` 依次发布蓝色预抓取、红色抓取、黄色抬升、紫色回撤四个位姿。箭头表示工具 +Z 方向。位置参考 `base_footprint`，工具为 `gen3_end_effector_link`。
- `/grasp_preview/markers` 随观测更新。抓取输入与标签各自最多 0.5 秒，时间差最多 0.25 秒。缺少有效输入时服务最多等待 5 秒。
- `/grasp_preview/trajectory` 仅在四段规划成功后发布。RViz 回放上一次成功的快照，纸箱移动后需重新请求。绿色纸箱显示实测位置，附着模型仅用于碰撞检查。
- 本地 MoveIt 场景使用 [B 架尺寸](../../manipulation/robot_manipulation/config/rack_geometry.yaml)，不读取 Gazebo 世界或真值。仅建模目标货架和单个直立纸箱。第一层托板为配置中的第二个盒子，抬升起点允许纸箱与托板有 2 mm 以内的测量重叠。机械臂与货架始终检查碰撞。
- [抓取参数](../../manipulation/robot_manipulation/config/grasp.yaml) 由预览和视觉执行共用。预览假设手爪已张开，闭爪按 0.31 rad 分 20 步检查，指垫与纸箱允许接触。检查两侧指垫位置后才将纸箱附着到末端，检查抬升和回撤路径。笛卡尔段时间用于动画，未验证实际夹持力、滑移或控制时序。
- 正常派单仍使用原有仿真服务。`gen3_preview` 不发送机械臂或夹爪命令。

## 第三阶段 · 视觉抓取执行

以下命令从仓库根目录执行，三种启动方式任选一种。默认 `PICK_MODE=simulation` 保留原有仿真真值流程。视觉模式支持 A、B、C 架各三层三列的直立小纸箱，使用 EKF、前置 AprilTag 和腕部点云，执行器不查询 Gazebo 物体坐标。

### 定点测试

```bash
SIM_WITH_ARM=gen3 PICK_MODE=vision_fixed ./robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_simulation.sh
```

第二个终端执行以下命令，会实际驱动仿真机械臂。

```bash
source robot_client/ros2_ws/install/setup.bash
ros2 action send_goal /robot/manipulation/pick robot_interfaces/action/PickAtDock '{object_id: rack_b_l01_c02}' --feedback
```

### 导航、对接和抓取

```bash
SIM_WITH_ARM=gen3 PICK_MODE=vision ./robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_simulation.sh
```

等到提示抓取已就绪，在第二个终端派单。

```bash
source robot_client/ros2_ws/install/setup.bash
ros2 run robot_task_client dispatch_pick RACK-C-L03-C03
ros2 topic echo /robot/tasks/status
```

### RMS 看板

```bash
PICK_MODE=vision ./robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_rms_simulation.sh
```

打开 http://127.0.0.1:8080 ，选择任意货位（例如 RACK-C-L03-C03），点击「导航并抓取」。不要同时用命令行派单。

### 验收

底盘静止后获取新观测，规划预抓、接近、抬升和回撤。规划通过才开爪和移动。夹爪先预闭合，再检查阻挡位置，按实测夹角复查携物路径。执行期间监视底盘漂移、关节反馈和夹角变化。

- `VISION_TIMEOUT` 表示没有收到符合时间和货位约束的观测。检查标签、腕部视野和时间戳。
- `END_STATE_MISMATCH` 表示关节未到位。检查控制器反馈和仿真碰撞。
- `GRASP_UNVERIFIED` 表示夹爪未在预期位置受阻，停止抬升。
- `VISION_PICK_GRIP_CONFIRMED` 仅表示动作完成且夹爪反馈符合预期。用 `gz model -m rack_c_l03_c03 -p`（按实际货位替换模型名） 独立对比抓取前后的高度和回撤位移，期望约 30 mm 和 118 mm。未实现放置、滑移视觉复核或自动恢复，重复测试前重置仿真。
