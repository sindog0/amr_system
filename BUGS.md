# AMR 项目 Bug 记录

各条记录包含现场现象、排查证据、修复位置和验证结果。日志与代码确认的事实和仍待验证的原因分别写在对应条目里。

## 1. RViz 雷达扫描与静态地图明显错位

**现象**　RViz 的红色雷达点能显示，但墙面和货架边缘与静态地图中的占用栅格明显错开。机器人移动后，部分位置的偏移更大。

**原因分析**　静态地图处于 `map` 坐标系，`/scan` 中的点处于雷达坐标系。RViz 要按扫描采样时刻查询 `map → odom → 底盘 → 雷达` 这条 TF 链，把点转换到地图坐标系。历史提交确认了仿真时钟桥接、模型选择、传感器桥接配置和里程计入口存在问题。这些改动同时落地，历史记录没有逐项测量各因素对偏移的贡献。初始位姿偏差、雷达外参错误以及运动中的里程计漂移，仍需通过静止与移动对照来区分。

**解决方案**

- 修正 Gazebo 到 ROS 的 `/clock` 桥接，统一 RViz 和 Nav2 的仿真时间。
- 启动时加载仿真专用 URDF，用 ROS 参数传递传感器桥接配置，并正确启动差速控制器。让导航读取实际发布的里程计话题。
- 后续用 EKF 融合轮式里程计的前向速度和 IMU 绕 Z 轴的角速度，由 EKF 提供连续的 `odom → base_footprint`，由 AMCL 根据雷达和静态地图修正 `map → odom`。EKF 处理局部运动估计，AMCL 处理全局定位。

**验证**　历史 RViz 截图中，多处货架边缘的雷达点一度贴近黑色占用边界，另有截图仍出现局部错位。没有完整的路线复测或定量误差记录。复查时用同一段扫描分别观察底盘坐标系和 `map` 坐标系，同时检查初始位姿、扫描时间戳及 TF，再比较静止、直行和转弯时多处墙面的对齐情况。

**代码位置**　[定位启动修复](https://github.com/sindog0/amr_system/commit/9bad4cc) · [Nav2 仿真时间和里程计修复](https://github.com/sindog0/amr_system/commit/2332f9b) · [EKF 参数](robot_client/ros2_ws/src/robots/wheeled/wheeled_localization/config/ekf.yaml)

## 2. Gen3 在通道开口处停住，换目标仍然失败

**现象**　2026-12-04，两次从出生点导航至 `ACCESS-B-C02`（`-1.499, 4.490` m）都在 `(-2.22, 2.40)` m 附近失败。随后提交充电任务，Nav2 从原地重规划时记录 `Start occupied`。

**原因分析**　日志先出现控制器的 `detected collision ahead`，随后倒车和原地旋转也因预测碰撞失败。将失败坐标叠加到 5 cm 分辨率的静态地图，车体中心距离旁边的障碍边缘约 40～43 cm。Gen3 加上轮廓边距后约为 0.84 × 0.71 m，车角在转向时可能扫入障碍区域。现有日志确认了代价地图中的碰撞风险，未记录实际接触或碰撞瞬间的车头角度。`Start occupied` 指的是当前起始位姿被判占用，因此换目标也无法直接解决。

**解决方案**

- 将 Gen3 的 Smac State Lattice 规划代价权重从 2.0 调到 4.0，使路线更倾向于较低代价、离障碍更远的位置。
- 将 Regulated Pure Pursuit 前视距离从 0.60 m 缩到 0.35 m，让车身更贴合规划中的拐弯路径。
- 加入 Rotation Shim Controller，在进入目标位置容差后以 0.35 rad/s 对准目标朝向。保留倒车跟踪、车体轮廓和碰撞检查。

**验证**　在 Gazebo 用原配置复现 `ABORTED`。修复后从同一出生点依次发往 `ACCESS-B-C02` 和 `CHARGE-01`，两段均通过 Nav2 Action 返回 `SUCCEEDED`，对应日志未再出现碰撞预警或起点占用。该次复测直接使用后台站点对应的地图坐标。

**复发与后续修复**　同一天，现场已加载上述参数仍在同一开口失败。从原点规划的路线经过开口中央，失败时 AMCL 与仿真位姿都显示车体已经偏左。旧行为树每秒重新生成并下发路径。调整后每秒验证现有路线，目标变化或路径失效时才重算，控制失败后清理局部代价地图并重新规划，再重试跟踪。曾尝试扩大规划轮廓边距，但复测中出现起点占用，恢复为原 0.02 m。最后将跟踪速度与前视距离都设为 0.28（分别为 m/s 和 m），保留靠近障碍时进一步减速，并调整转向和倒车的规划代价，让规划器更愿意提前调整朝向。

**复发后的验证**　隔离运行 RMS、MQTT 和 Gazebo，经 RMS HTTP 接口从出生点派单至 `ACCESS-B-C02`，再派单至 `CHARGE-01`，后台均收到 `succeeded`。新的 Gazebo 实例再次从出生点派单至 `ACCESS-B-C02`，后台仍收到 `succeeded`。其中一次在下一任务开始时，AMCL 位姿与上一站目标相差约 0.23 m，未验证精确停靠。

**代码位置**　[Gen3 行为树](robot_client/ros2_ws/src/robots/wheeled/wheeled_navigation/config/wheeled_gen3/navigate_with_corner_recovery.xml) · [Gen3 导航参数](robot_client/ros2_ws/src/robots/wheeled/wheeled_navigation/config/wheeled_gen3/nav2_params.yaml)

## 3. 车端已无任务，后台还显示上一单“导航执行中”

**现象**　页面持续显示旧单执行中，机器人实际上已经空闲。新任务还可能因为后台判定旧订单未结束而被拒绝。

**原因分析**　RMS 将订单存在 Node.js 进程内存的 `Map` 中。旧逻辑用 MQTT 回执推进订单状态，只为等待接单的订单设置了超时。一旦进入执行中，终态回执丢失或任务执行器重启，旧记录就一直留在执行中。机器人的普通在线心跳也无法确认某个订单是否还在执行。

**解决方案**　任务执行器每秒报告当前任务、最近一次结果或空闲。车端网关在 MQTT 设备状态中附带任务快照，RMS 按 `order_id` 对账。收到同一订单的终态就补齐结果。超过 5 秒无法确认时，页面显示等待车端确认。收到明确的车端快照，确认旧单已经不在执行时，将其标为中断并释放派单。没有任务快照时保留状态待确认，避免把通信中断当作任务已结束。

**验证**　用实际 RMS、MQTT Broker 和模拟 Nav2 执行任务，在导航中重启任务执行器。旧单转为 `interrupted`，下一单到达 Nav2。另验证了丢失终态回执时可从同一订单的快照恢复结果。

**代码位置**　[后台订单对账](rms_server/device/orders.mjs) · [车端 MQTT 快照](robot_client/ros2_ws/src/services/robot_agent/src/mqtt_bridge.cpp) · [任务执行器](robot_client/ros2_ws/src/services/robot_task_executor/src/task_executor.cpp)

## 4. 仿真控制器重复加载，机器人启动后退出

**现象**　启动时控制器 spawner 先报 `Controller already loaded`，紧接着报 `Failed to configure controller`。其余车端节点随后被 launch 停止。

**原因分析**　日志表明 spawner 联系到的控制器管理器里已经有同名控制器。历史 launch 还存在一个具体错误：本应启动 `diff_drive_controller` 的 spawner 又传入了 `joint_state_broadcaster`。另一个需要排查的触发条件是先前的仿真实例退出不完整，旧控制器管理器仍在运行。

**解决方案**　更正 spawner 的目标名称。一键脚本启动前检查已存在的工厂世界和控制器管理器，依次等待世界、关节状态广播器和差速控制器就绪。退出时按进程组清理该脚本启动的 launch。

**验证**　后续 Gazebo 联调中控制器成功加载并进入 active，Gen3 仿真模型执行了两段导航。

**代码位置**　[重复加载修复](https://github.com/sindog0/amr_system/commit/9bad4cc) · [仿真一键启动脚本](robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_simulation.sh)

## 5. 仿真启动后网页打不开，或页面里没有机器人

**现象**　只运行 Gen3 仿真启动命令后，浏览器访问 8080 失败。另一次在用户主目录运行 `npm --prefix rms_server start`，npm 报 `ENOENT`，尝试打开用户主目录下的 `rms_server/package.json`。

**原因分析**　仿真脚本启动 Gazebo、ROS 和车端网关。网页由独立的 RMS 进程提供，MQTT Broker 则负责在 RMS 与车端之间传输消息。只启动仿真时，RMS 可能没有监听 8080。网页能打开时，若车端未连接到 RMS 使用的 Broker，机器人仍不会出现。npm 的相对路径参数从当前目录解析。

**解决方案**　在项目根目录运行 `npm --prefix rms_server start`，也可以给 `--prefix` 传入仓库中 `rms_server` 的绝对路径。单独启动 Mosquitto，并让 RMS 和车端网关使用同一 Broker 端口，本机关联的配置使用 18883。依次检查 HTTP 端口、MQTT 连接、车端心跳。

**验证**　排查期间确认过 RMS 监听 8080 并连上 18883，也观察到车端网关停运时后台没有车端心跳。端到端联调中，通过 RMS HTTP 提交货位订单，验证了 MQTT 下发、Nav2 接单和结果回传。

**代码位置**　[RMS 启动说明](rms_server/README.md)

## 6. 新建 ROS 2 C++ 包后，VS Code 的头文件反复标红

**现象**　已安装的 `nav2_msgs`、`rclcpp`、`rclcpp_action` 等头文件被 IntelliSense 标红。早期的状态监控包还遇到过 CMake 找不到已列为目标依赖的 `nav_msgs`。

**原因分析**　编辑器曾只读取某一个仿真包的编译数据库，新包的源文件还没有对应的编译参数，备用查找路径也没有覆盖 Jazzy 头文件。状态监控包的 CMake 另缺少 `find_package(nav_msgs REQUIRED)`。

**解决方案**　VS Code 使用 ROS 工作区汇总的 `build/compile_commands.json`，并把 Jazzy 的头文件目录设为备用查找路径。在工作区的 `colcon_defaults.yaml` 默认开启编译数据库导出。各包继续在 CMake 和 `package.xml` 声明实际依赖。

**验证**　构建了 `robot_diagnostics` 和 `robot_task_client`，并分别使用它们的真实编译参数检查相关头文件通过。新包构建后，编译数据库出现对应源文件条目。

**代码位置**　[工作区 colcon 默认配置](robot_client/ros2_ws/colcon_defaults.yaml) · [本地 IntelliSense 配置](.vscode/c_cpp_properties.json)

## 7. Gen3 从导航到抓取要两分多钟，先查哪一段

**2026-12-14 · ROS 2 Jazzy · Gazebo 工厂仿真 · B 架第一层第二箱**

同样是“小车停住、机械臂没动”，可能是导航还在转向、对接后没通过静止检查，也可能是 MoveIt 拒绝了轨迹。先找最后一个成功的步骤，再查下一步需要满足的条件。

| 现场看到的现象 | 第一条要找的证据 | 排查记录 |
|---|---|---|
| 修改 YAML 后行为没变 | 节点实际读取的参数 | [第 8 节](#8-改了参数为什么没生效) |
| 车停在通道口，换目标也失败 | 规划器是否报 `Start occupied` | [第 9 节](#9-错误码-205-车没撞墙为什么规划失败) |
| 已到货架附近，还在原地转 | 行为服务器是否真的执行了 `Running spin` | [第 10 节](#10-原地转了约-50-秒时间花在哪里) |
| 导航成功，机械臂没动 | 是否进入 `PICKING`，任务的 `detail` 是什么 | [第 11 节](#11-对接成功后机械臂为什么没动) |
| 夹住后整个仿真变慢 | 接触前后的仿真实时率 | [第 12 节](#12-夹住纸箱后仿真为什么慢了一半) |
| 机械臂动了，纸箱还在架上 | 纸箱的位移和最低点离架高度 | [第 13 节](#13-机械臂执行成功为什么仍然抓空) |

### 第一步，按任务 ID 找齐日志

[dispatch_pick](robot_client/ros2_ws/src/services/robot_task_client/scripts/dispatch_pick) 提交 `navigate_and_pick`，目标是 `rack_b_l01_c02`。服务返回 `accepted=True` 只说明任务已接收。实际执行由 [task_executor](robot_client/ros2_ws/src/services/robot_task_executor/src/task_executor.cpp) 协调。

在已加载工作区的终端里，先观察任务状态。下面的命令只读数据，不会再次派单。

```bash
ros2 topic echo /robot/tasks/status
```

记下 `task_id`，用它找出同一任务的状态变化。下面用最终成功的一单举例，复查时替换成自己的 ID。

```bash
task_id=pick-b-0c1ca89717ee
grep -H -F "$task_id" ~/.ros/log/task_executor_*.log
```

对照同一时间段的 `planner_server`、`controller_server`、`behavior_server`、`opennav_docking` 和 `move_group` 日志。下游节点未必打印任务 ID。多次启动过仿真时，按时间戳核对，避免把上一次的错误算到这一次。

### 第二步，用相邻状态的时间戳相减

将进入 `NAVIGATING` 记为第 0 秒。最终一轮在第 23.35 秒进入 `DOCKING`，第 33.40 秒进入 `PICKING`，第 80.70 秒返回 `SUCCEEDED CARTON_PICKED`。因此对接及检查用时约 10.05 秒，包含等待底盘稳定的时间。

| 阶段，按现实经过时间统计 | 优化前 `pick-b-9fbdaff0dc3c` | 最终复测 `pick-b-0c1ca89717ee` |
|---|---:|---:|
| 导航 | 74.68 s | 23.35 s |
| 对接与抓取前检查 | 8.29 s | 10.05 s |
| 抓取，包括规划、夹持、抬升和回撤 | 61.00 s | 47.30 s |
| 总耗时 | 143.97 s | 80.70 s |

**如何读表**　两次成功任务相差约 63 秒，其中约 51 秒来自导航。对接反而多用了约 1.76 秒。先查导航可以获得最大的时间收益。两次运行的总耗时相差约 44%，这个数字不能代表平均提速或抓取成功率。

## 8. 改了参数为什么没生效

**现象**　基础文件里全局膨胀层的 `cost_scaling_factor` 明明写着 `0.6`，运行时却是 `5.0`。

1. 先确认机器人型号和启动入口。普通底盘与 Gen3 曾共用一份基础 YAML。
2. 分开查询全局、局部两张地图。衰减系数决定代价随距离下降得多快，膨胀半径决定作用范围，单位是米。不要把两行数值混用。
3. 沿启动脚本追到 launch。旧版在加载基础 YAML 后，又用 `navigation_overrides.yaml` 将两个衰减系数写成了 `5.0`。这解释了为什么只改基础文件没有效果。
4. 检查是否启动了旧工作区。之前从仓库根目录编译还会扫描到 `vendor/src` 下的 ROS 1 包，出现找不到 `catkin` 的错误。编译 ROS 2 包时从 `robot_client/ros2_ws` 执行，再加载该工作区。

```bash
ros2 pkg prefix --share wheeled_navigation
for layer in global local; do
  node="/${layer}_costmap/${layer}_costmap"
  ros2 param get "$node" inflation_layer.cost_scaling_factor
  ros2 param get "$node" inflation_layer.inflation_radius
done
ros2 param get /controller_server FollowPath.inflation_cost_scaling_factor
```

**修改与复查**　[启动脚本](robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_simulation.sh) 通过 `robot_model:=wheeled_gen3` 选择[独立配置目录](robot_client/ros2_ws/src/robots/wheeled/wheeled_navigation/config/wheeled_gen3/)。导航、AMCL、速度平滑各有一份配置。清理了重复键并修正了 `movement_time_allowance` 的拼写。重启后重新查询，当前 Gen3 文件中两层衰减系数均为 `5.0`，半径均为 `0.80 m`。RPP 的膨胀衰减系数应与局部地图一致。旧记录里的 `0.65 m` 是早期运行值。

## 9. 错误码 205 车没撞墙为什么规划失败

**现场**　任务 `pick-b-8483fd0494c9` 还剩 2.64 m，返回 `NAV2_EXECUTION_FAILED`。第 2 节记录了同一通道早期的问题，本次补充实际测量。

1. **查错误属于哪个动作。** 规划器记录从 `(-2.17, 2.60)` 到 `(-1.40, 4.10)` 失败，原因是 `Start occupied`。本机 `ComputePathToPose` 的 205 表示重规划时起点被占用，起点就是车当时所在的位置。
2. **向前读日志。** RPP 先报 `detected collision ahead`。随后行为服务器执行旋转、后退，两者均被碰撞预测中止。最后规划器拒绝从当前位置重新出发。只看最后一行会漏掉前面的过程。
3. **停车后比较定位与仿真真值。** 本场景地图和世界坐标已对齐。Gazebo 位置约为 `(-2.111, 2.549)`，TF 位置约为 `(-2.168, 2.557)`。平面误差约 5.8 cm，主要向墙侧偏。换场景必须先确认坐标原点、方向、车体参考点和采样时间一致。
4. **量车角到墙的距离。** 用车身矩形按实际朝向旋转，再量到墙体的最短距离。按 Gazebo 位姿约 10.1 cm，按定位位姿约 4.3 cm，再计入轮廓外扩后只剩约 1.8 cm。地图每格宽 5 cm，车角和墙可能落入同一格。
5. **叠加轮廓验证。** 读取两张原始代价地图，在各自坐标系叠加 `published_footprint`。停车后局部轮廓边缘最大代价为 254，表示障碍栅格。全局为 253，处于内切膨胀区。两张图的采样时刻和栅格原点不同，停车后的读数不能还原失败瞬间的每一个栅格。

```bash
ros2 interface show nav2_msgs/action/ComputePathToPose | grep START_OCCUPIED
gz model -m wheeled_robot -p
ros2 run tf2_ros tf2_echo map base_footprint
```

**处理原则**　先在 RViz 查看全局路径、局部地图、激光和车身轮廓。若路径本身贴墙，检查规划代价和车体余量。若整段墙的激光点都偏向一侧，回到第 1 节排查定位与 TF。保留真实车身尺寸和碰撞检查。后续正向路线通过了该通道，仍需用不同初始位姿复测。

## 10. 原地转了约 50 秒，时间花在哪里

**第一步，区分恢复旋转和主动对齐。** 第 9 节的故障有 `Running spin`。另一次成功任务 `pick-b-a4629a5006da` 用时约 75.85 秒才到预对接点，速度记录显示先倒车约 26 秒，再长时间发出低速转向指令。看到原地转圈时，先查行为服务器有没有执行恢复动作。

**第二步，同时看三处速度。** 在三个终端中分别运行下列命令，观察同一时段的 `linear.x` 和 `angular.z`。负线速度表示倒车，线速度接近零而角速度持续非零意味着原地转向。

```bash
ros2 topic echo /gen3/cmd_vel_raw
ros2 topic echo /diff_drive_controller/cmd_vel
ros2 topic echo /odometry/filtered
```

| 观察结果 | 下一步 |
|---|---|
| 原始指令已很慢 | 检查控制器当前处于跟踪、减速还是朝向对齐 |
| 原始指令快，平滑后很慢 | 检查速度平滑器上限、加速度和输入频率 |
| 两路指令接近，里程计明显更慢 | 对照 Gazebo 实际姿态变化，区分底盘跟踪与里程计估计误差 |

**第三步，分轮改动。** 在[Gen3 导航参数](robot_client/ros2_ws/src/robots/wheeled/wheeled_navigation/config/wheeled_gen3/nav2_params.yaml)中做了两轮测试。

| 试验 | 改动 | 结果与下一步 |
|---|---|---|
| 原始路线 | 允许倒车，起步转向阈值约 180° | 底盘常收到约 0.08～0.11 rad/s 的转向指令。需要同时查路线和旋转控制 |
| `pick-b-32274006008e` | Rotation Shim 用上次指令计算速度斜坡，设置 `closed_loop: false`，旋转目标 0.35 → 0.50 rad/s | 转向指令累计约 3.2 秒，但倒车仍约 39 秒，导航 57.74 秒，最后对接偏差超限 |
| `pick-b-01c2f274c1d6` | Smac 关闭倒车扩展，RPP 关闭倒车跟踪，起步对齐阈值改为 0.785 rad，旋转代价从 3 降到 2 | 正向通过，导航 24.39 秒，原地转向约 5.95 秒，完整抓取成功 |

**最终复测**　以线速度绝对值小于 0.01 m/s、角速度绝对值大于 0.01 rad/s 估算转向时间。最终任务底盘转向指令累计约 5.45 秒。原始指令、平滑后指令、里程计的转向角速度绝对值均值分别约为 0.48、0.48、0.32 rad/s。平滑器在该轮没有明显压低指令。第一轮同时改了反馈方式和目标速度，无法独立量化两者的贡献。

**适用范围**　当前 Gen3 普通规划采用正向路线，恢复行为仍可后退。需要倒车入库时应单独验证规划方向、跟踪方向和起步对齐策略。未放宽 AprilTag 对接验收条件。

## 11. 对接成功后机械臂为什么没动

**现场**　任务 `pick-b-2e82f9c14d3f` 显示 `distance_remaining: 0.0`、`nav_error_code: 0`，最终却返回 `BASE_NOT_SETTLED`。这两个数字只说明导航阶段没有报告错误。

1. 在任务日志中找到 `NAVIGATING → DOCKING → FAILED`。缺少 `PICKING`，先查进入抓取阶段的条件。
2. 对接日志显示 `Docking was successful!`，约 0.59 秒后任务失败。搜索 `BASE_NOT_SETTLED`，定位到 [sim_pick_server.cpp](robot_client/ros2_ws/src/simulation/robot_sim_evaluation/src/sim_pick_server.cpp)。
3. 旧逻辑只比较间隔 0.5 秒的两个 Gazebo 位姿。位移超过 5 mm 或旋转超过 0.02 rad 就立即失败。旧日志没记录具体数值，无法区分本次是余速、车身晃动还是角度变化。
4. 保留原阈值。进入静止检测后先等 0.5 秒取第一帧，再每隔至少 0.5 秒取新帧。连续两个区间都达标才放行，超限清零，总等待上限 5 秒。每次记录位移、转角和连续达标次数。等待期间支持取消，缺少新位姿时单独报错。
5. 复测 `pick-b-9fbdaff0dc3c` 先后出现 `stable 1/2`、`stable 2/2`，随后进入 `PICKINyao qing cG` 并成功。以后若连续多次超限，先对照底盘速度和漂移量，再决定查制动还是仿真接触。

| 同一阶段可能出现的错误 | 应检查的内容 |
|---|---|
| `APRILTAG_LOST_AFTER_DOCKING` | 对接后是否仍收到新鲜的 `/rack_b/dock_pose`，图像时间戳对应的 TF 是否可用 |
| `APRILTAG_DOCK_ALIGNMENT_OUT_OF_TOLERANCE` | 标签换算到底盘坐标后的平面距离和朝向。当前检查限值为 0.065 m、0.15 rad |
| `GAZEBO_BASE_OR_CARTON_POSE_UNAVAILABLE` | 世界是否暂停，位姿消息中是否同时包含机器人和目标纸箱 |
| `BASE_NOT_SETTLED` | 查看连续的 `Base drift`，检查最后一条速度指令和车体实际运动 |

## 12. 夹住纸箱后仿真为什么慢了一半

**先理解测量值。** 实时率 RTF = 仿真经过时间 ÷ 现实经过时间。RTF 为 0.4 时，仿真推进 1 秒约需现实 2.5 秒。一次任务结束后读到 0.53，只能说明采样时慢。要知道从哪一步开始慢，必须对齐动作时间和仿真统计。

### 第一步，从空场景逐项加负载

在独立的 ROS 域和 Gazebo 分区中测试，未连接 RMS 或实车。每次记录所在阶段，并用同一时间窗首尾两条统计消息的 `sim_time` 和 `real_time` 差值计算 RTF。暂停或重置世界后重新开始采样。

```bash
gz topic -e -t /world/factory_map/stats -n 36
nvidia-smi --query-gpu=name,utilization.gpu,power.draw --format=csv
pgrep -af '^gz sim server$'
```

找到本次仿真的服务端 PID 后，可用 `pidstat -t -u -p <PID> 1 5` 观察每个线程。把 `<PID>` 换成实际数字。单线程接近 100% 时，即使整机 CPU 利用率较低，主循环也可能来不及完成每一步。

| 采样阶段 | RTF | 判断 |
|---|---:|---|
| 工厂场景 | 1.00 | 场景单独运行可跟上实时 |
| 加载机器人 | 0.98 | 机器人静置时影响较小 |
| 完整系统导航、对接、伸臂 | 0.85～0.90 | 正常运行也有开销，但未复现明显下降 |
| 夹爪闭合接触纸箱 | 0.39～0.41 | 下降出现在接触阶段 |
| 抬升、回撤及继续夹持 | 0.43～0.45 | 动作结束后仍慢，优先查持续接触 |

### 第二步，做对照实验，记录没起作用的尝试

| 怀疑因素 | 对照结果 | 决定 |
|---|---|---|
| GPU 渲染 | Ogre 日志确认使用 RTX 4080 SUPER。夹持期间 GPU 约 11%～30%，Gazebo 主线程约占一个核心的 94%～95% | 优先排查物理计算。仅凭利用率不能确定具体耗时函数 |
| 工厂墙体过多 | 在隔离实例静止时移除 508 个墙体碰撞盒，RTF 从 0.953 变为 0.957 | 不改正式工厂地图 |
| AprilTag 检测负载 | 静止时暂停检测约 0.975，恢复约 0.956 | 保留视觉检测 |
| CPU 调度 | 静止时限定能效核约 0.815，限定性能核约 0.960 | 有影响，未将特定机器的核心编号写入启动脚本 |
| 物理步长 | 静止时将 1 ms 改为 2 ms 未见明确收益 | 恢复 1 ms，保留接触计算精度 |

这些短时实验主要在静止状态完成，只用于安排后续排查顺序。没有在持物时逐项重复，也没有测出碰撞检测和约束求解各自的耗时占比。

### 第三步，改接触几何，保留外观和抓取验证

1. 检查 Robotiq 2F-85 的模型。视觉使用 DAE，指尖碰撞使用 STL。夹持时左右指尖持续与纸箱接触，物理引擎还需要处理摩擦和关节约束。
2. 从 STL 量得左右夹持面位于各自指尖坐标系的 `x = ±25.26 mm`。[Gen3 启动文件](robot_client/ros2_ws/src/simulation/wheeled_gen3_gazebo/launch/wheeled_gen3_gazebo.launch.py) 展开 Xacro 后，为每个指尖生成夹持面和指根两个碰撞盒。[共用启动文件](robot_client/ros2_ws/src/simulation/wheeled_gazebo/launch/wheeled_gazebo.launch.py) 接收展开后的模型。直接查看厂商 Xacro 仍会看到 STL。
3. 对比替换前后的 XML，去掉这两处碰撞定义后其余内容一致。外观、关节、质量和惯量都保留。盒体是近似几何，换夹爪或货物尺寸时要重新核对接触位置。
4. 先保持原控制器参数测试。`pick-b-01c2f274c1d6` 成功抬升 3 cm，回撤时 RTF 约 0.78。说明简化指尖有实际收益。
5. 再看夹爪反馈。旧日志曾记录 `Gripper stopped at 0.314 rad after timeout`。旧程序等待 Action 结果最多 8 秒，取消后还要确认关节是否停住。简化后夹持角稳定在约 0.31 rad，速度已足够低。[控制器配置](robot_client/ros2_ws/src/simulation/wheeled_gen3_gazebo/config/controllers.yaml) 保留 `allow_stalling: true` 和 0.001 rad/s 的速度阈值，将 `stall_timeout` 从 1 秒调到 0.5 秒。上层仍保留 8 秒超时兜底。

**最终复测**　从接近轨迹执行完成到抬升开始约 1.85 秒，期间包含夹爪动作和状态确认。抬升和回撤附近的采样窗口约为 0.77～0.86，任务结束后的窗口约为 0.94。关节停滞只允许进入抬升测试，是否夹住仍要检查纸箱。

## 13. 机械臂执行成功为什么仍然抓空

**先区分三个结果。** MoveIt 的 `Execute request success!` 表示轨迹执行完成。夹爪停滞表示关节停止运动。只有纸箱离开货架并随夹爪回撤，任务才返回 `CARTON_PICKED`。

### 情况一，预抓取轨迹没有通过检查

1. `pick-b-776c4c334da0` 和 `pick-b-e2777f891264` 都返回 `PREGRASP_PLAN_FAILED`。向前搜索 `ValidateSolution` 和 `Found a contact`，发现候选轨迹中的指尖会碰到 `pick_factory_rack_b`。这两轮在执行前停止，不能据此断言机器人已经撞上货架。
2. 有些失败在上层只收到通用错误码 `99999`。只匹配 `INVALID_MOTION_PLAN` 可能错过重规划机会。还观察到相同目标的预抓取执行时间从约 25 秒到 54 秒不等。
3. [PickExecutor::move_to_pose](robot_client/ros2_ws/src/manipulation/robot_manipulation/src/pick_executor.cpp) 现在从同一静止起点最多请求 6 条候选轨迹。每次发起规划前检查取消状态和 5 秒时间预算，已发出的请求可能晚于预算返回。只比较规划成功、轨迹非空且预计时长为正的候选，选最短的一条执行一次。没有有效候选就报错，保留碰撞检查和原速度上限。
4. 最终一轮选中的轨迹预计 23.43 秒，现实执行约 27.11 秒。规划给出的是轨迹时间，实际等待还受仿真实时率和执行开销影响。

### 情况二，动作完成但纸箱被推走

| 任务 | 实测现象 | 如何判断 |
|---|---|---|
| `pick-b-92e96a8e76eb` | 夹爪接近全闭，重试时出现关节越界和起始状态碰撞 | 最后一条错误来自重试。要回看第一次闭合与抬升发生了什么 |
| `pick-b-c1a17866e3da` | 纸箱沿 Y 移动约 9 cm，Z 增量为 0 | 纸箱被推走，抬升失败 |
| `pick-b-84a577b3aee0` | 将工具偏移从 0.124 m 改到 0.146 m，减少伸入 22 mm。纸箱沿 X 偏移 5.9 cm，仍未抬起 | 这次实验未解决抓空，已恢复原抓取深度 |
| `pick-b-0c1ca89717ee` | 纸箱位移约为 `(0, 0.033, 0.030) m`，最低点离架 3 cm，回撤检查通过 | 确认纸箱随夹爪运动 |

[抓取验证代码](robot_client/ros2_ws/src/simulation/robot_sim_evaluation/src/sim_pick_server.cpp) 除了检查纸箱中心上升量，还根据纸箱姿态计算最低角点。纸箱倾斜时中心可能升高，但一个角仍压在货架上。当前要求中心至少上升 6 mm、最低点离架至少 4 mm、水平偏移不超过 5 cm。回撤时还要求纸箱沿退出方向移动至少 8 cm，且高度和横向偏移在允许范围内。

## 14. 下次如何复测，哪些问题还没解决

**固定测试条件。** 本轮使用独立 Gazebo 实例，从工厂原点出发，预对接点为 `(-1.399, 4.10, 1.570796)`，单位为米、米、弧度。目标为 `rack_b_l01_c02`。没有连接 RMS 或实车。对照时保持初始车姿、纸箱位置、机械臂收拢姿态和图形界面负载一致。

1. 确认当前终端只连接测试仿真。记录提交版本、未提交的配置差异和节点实际参数。每轮开始前恢复纸箱和机器人初始状态。
2. 先启动第 7、10、12 节的采样，再在仿真工作区运行一次 `ros2 run robot_task_client dispatch_pick`。保存接单 ID，等到终态后再开始下一轮。
3. 同时记录成功和失败。建议用相同配置连续做 10 轮，分别统计成功率、成功任务耗时中位数、最长耗时及失败阶段。启动失败单独记，避免和已接单任务混在一起。
4. 每次只改一组相关参数。若新设置让单次运行更快，却增加抓空、贴墙或丢标签的次数，先恢复上一组已验证配置，再做对照。

| 任务 ID / 版本 | 导航 s | 转向 s | 对接及检查 s | 夹持 RTF | 离架高度 | 总耗时 s | 终态及第一条异常 |
|---|---:|---:|---:|---:|---:|---:|---|
| `pick-b-0c1ca89717ee` / 本轮最终配置 | 23.35 | 5.45 | 10.05 | 0.77～0.86 | 30 mm | 80.70 | `SUCCEEDED CARTON_PICKED` |

**仍待验证**

- 最终配置完成了一次完整成功测试。中间配置出现过标签丢失、对接偏差超限、预抓取规划失败和抓空。仍需重复测试，尤其要记录夹爪闭合前纸箱是否已移动。
- 一次隔离启动中，`velocity_smoother/change_state` 响应超时，尚未派单。复现时先查 `ros2 lifecycle get /velocity_smoother` 和生命周期管理器日志。
- 最终任务返回成功后，Gazebo 和 MoveIt 在关闭阶段均记录了 `Segmentation fault`。应单独复现启动后直接退出、空闲退出和持物退出，保留调用栈及退出顺序。尚未确定原因。

## 15. 安装腕部相机后，对接成功但机械臂没有动作

**现场**　2026-12-15，任务 `pick-b-1d65b3b2461d` 从 `DOCKING` 转到 `PICKING`，随后返回 `PREGRASP_PLAN_FAILED`。

**排查过程**

1. 先按任务 ID 查状态。进入 `PICKING` 说明导航、对接和抓取前的到位检查都已通过。
2. 查同一时间的 `move_group` 日志。最早的失败发生在 `CheckStartStateCollision`，腕部相机同时与腕座 `gen3_bracelet_link`、夹爪底座 `gen3_robotiq_85_base_link` 接触。此时还没有生成轨迹，延长执行超时无法解决。
3. 展开 Xacro，沿相机和夹爪底座向上查父关节。两者固定在末端，末端又固定在腕座上，三者相对位置不随机械臂运动改变。

**修复**　在 [MoveIt SRDF](robot_client/ros2_ws/src/robots/wheeled/wheeled_gen3_moveit_config/config/wheeled_gen3.srdf) 中仅允许这两对固定件接触。保留相机碰撞盒，继续检查手指、其他活动连杆和货架。更换支架后需重新核对。

**复测**　两轮均通过预抓取规划，后续结果不同。

| 任务 | 结果 | 判断依据 |
|---|---|---|
| `pick-b-6204c3999e77` | 闭爪后抬升失败 | 抬升路径完成率为 0%，重试时夹爪与 B 架发生规划碰撞。最终错误仍是预抓取失败，要回看首次抬升日志 |
| `pick-b-37b112b8bbf7` | `SUCCEEDED CARTON_PICKED` | 纸箱最低点离架 30 mm，回撤验证通过，全程约 87.4 秒 |

本轮抓取目标仍取自 Gazebo。腕部视觉定位已单独验证，尚未用于这两轮抓取。最后一轮退出时 MoveIt 和 Gazebo 仍报段错误，见第 14 节。

## 16. 一键启动后对接服务停在 inactive

**排查**　启动日志出现 `failed to send response to /docking_server/change_state (timeout)`。执行 `ros2 lifecycle get /bt_navigator` 得到 `active`，但 `ros2 lifecycle get /docking_server` 得到 `inactive`。此时即使派单服务已经出现，对接流程也未就绪。

**处理和验证**　在 [对接启动文件](robot_client/ros2_ws/src/simulation/wheeled_gen3_gazebo/launch/rack_docking.launch.py) 中将生命周期管理器延后 2 秒启动，给服务发现留出时间。重启后对接服务进入 `active`。日志能确认响应超时，尚不能证明 DDS 发现延迟是唯一原因。后续复测要单独记录冷启动成功率。

## 17. 把纸箱加入碰撞场景后，直线接近只能完成 83.33%

**复现条件**　第二阶段独立预览使用腕部点云测得的纸箱中心、AprilTag 测得的货架参考系和已知尺寸。纸箱在闭爪之前作为障碍物参与检查。

1. 沿用原抓取工具偏移 124 mm，预抓取通过，接近路径停在 83.33%。查看 MoveIt 碰撞对，发现纸箱和夹爪底座重叠。
2. 改为 147 mm 时接近完成率达到 100%，但在模拟闭爪时左侧内连杆触碰纸箱。只检查机械臂到达抓取点会漏掉这一步。
3. 将[预览工具偏移](robot_client/ros2_ws/src/manipulation/robot_manipulation/config/grasp.yaml) 改为 160 mm，在 20 个闭合采样点检查碰撞，核对两侧指垫与纸箱侧面的位置，再附着纸箱检查抬升和回撤。
4. 原位、世界系平移 (−30, +30) mm 并偏转 +10°、平移 (+30, −30) mm 并偏转 −10° 的三组预览均完成四段规划。移走纸箱后返回 `No fresh stable carton`。

**验证边界**　160 mm 仅用于[规划预览](robot_client/ros2_ws/src/manipulation/robot_manipulation/src/grasp_planner.cpp)。接触位置符合几何条件仍可能滑脱，需要第三阶段单独验证实际夹持和离架。原有派单抓取参数未修改。

## 18. 视觉规划成功，闭爪后却没有抓住纸箱

**现象**　定点仿真中，接近轨迹执行成功。直接闭合到 0.79 rad 时实际读数接近 0.789 rad，纸箱横移约 66 mm，程序返回 `GRASP_UNVERIFIED`。

1. 在同一抓取位姿张开夹爪、复位纸箱，先给 0.26 rad，再给 0.36 rad。反馈显示夹爪在 0.3098 rad 受阻，纸箱平移不到 1 mm。大幅闭合指令可能在接触时推开纸箱。
2. 另一次测试中，纸箱没有移动，夹爪却到达 0.359 rad。检查 `/gen3_arm_controller/controller_state` 的 reference 和 feedback，第五关节相差约 0.74 rad，控制器仍报告成功。两次空抓的表现不同，应分别查接触过程和机械臂实际位置。
3. [规划器](robot_client/ros2_ws/src/manipulation/robot_manipulation/src/grasp_planner.cpp) 从同一起点比较最多十二条预抓取轨迹，兼顾耗时和腕部转动余量。[执行器](robot_client/ros2_ws/src/manipulation/robot_manipulation/src/vision_pick_server.cpp) 每段运动后复核七个关节，任一误差达到 0.01 rad 就停止。分段闭爪后同时检查受阻标志和关节角。
4. 定点复测中纸箱中心高度从 0.665 m 变为 0.695 m，世界系 Y 从 5.420 m 变为 5.302 m。Gazebo 坐标只用于测试验收。关节误差的物理成因仍需复现，反馈检查能拦截错误，无法保证每次抓取都成功。

## 19. 对接完成后偶发 VISION_TIMEOUT，腕部相机仍能看到纸箱

**复现条件**　将 B 架纸箱沿世界系 X、Y 分别平移 +30 mm、−30 mm，偏转 −10°。一次导航对接后底盘停在 (−1.40521 m, 4.57248 m, 1.49494 rad)。按此停车位姿重新生成机器人，可复现超时。

1. 同时检查 `/perception/carton_pose_stable` 和 `/rack_b/reference_pose`。前者持续输出约 (0.810, 0.126, 0.664) m，后者没有新消息。抓取规划缺少货架参考系。
2. 保存前置相机 `/camera/image_raw` 的灰度帧。在这个视角，标签黑边有一条约一像素宽的亮缝。OpenCV 在原图和两倍放大图中都没有找到标签。对同一帧做 3×3 高斯滤波后识别出 ID 12。合成带亮缝的标签也能复现漏检。
3. [标签检测](robot_client/ros2_ws/src/perception/robot_tag_detection/src/tag_corners.hpp) 优先使用原图，未发现目标时尝试轻微滤波，再尝试放大原图。保留唯一 ID、重投影误差、位姿时效和货位检查。
4. 同一停车位姿复测，货架参考点恢复为约 (0.758, 0.052, 0) m。纸箱从 (−1.469, 5.390, 0.665) m 移至 (−1.48946, 5.27398, 0.69499) m，抬升约 30 mm，水平回撤约 118 mm。
5. 运行 `colcon test --packages-select robot_tag_detection --return-code-on-test-failure` 检查正常、亮缝、无标签和重复标签四种输入。遮挡或缺失标签时仍应停止抓取。

## 20. 闭爪成功，抬升时出现 LIFT_END_STATE_MISMATCH

修复标签检测后，完整派单测试中曾出现第五关节跟踪误差。通过 `ros2 topic echo /gen3_arm_controller/controller_state --once` 对照指令与反馈，目标为 +3.14159 rad，反馈为 −3.00456 rad。按最短角距离计算仍相差 0.137 rad，超过 0.01 rad 的验收阈值。当时纸箱只抬高约 6 mm，已出现倾斜。

第五关节是连续关节。目标恰好落在 ±π 附近，跨界跟踪是待排查因素。视觉规划现在对第五、第七关节接近角度边界的预抓取解增加代价。执行前逐点检查，若腕部角度达到 π−0.01 rad 或更大，返回 `WRIST_WRAP_RISK`。该限制针对当前仿真轨迹，未改变机械臂物理限位，也未放宽关节到位检查。

首次加上边界检查后，曾在执行前收到 `WRIST_WRAP_RISK gen3_joint_5`，纸箱保持原位。将检查提前到候选轨迹筛选阶段，前两次按末端位姿规划，随后用不同的初始关节角求逆运动学解，排除碰撞和越界轨迹。在同一停车位置重新请求抓取，纸箱最终高度为 0.695 m，水平回撤约 118 mm。该结果验证了规划绕开的可行性，尚未确定控制器误差的底层成因。

完整回归任务 `pick-b-d35926e35aae` 从起点通过 `dispatch_pick` 派发，纸箱平移 (+30, −30) mm、偏转 −10°，任务返回 `SUCCEEDED / VISION_PICK_GRIP_CONFIRMED`。Gazebo 实测最终位置 (−1.48953, 5.27371, 0.69500) m，抬升 30 mm、水平回撤 118 mm。

## 21. 第三层有纸箱，点云却无法定位

在 C 架第三列对接后，前置相机能识别标签 16。检查腕部点云，纸箱正面的有效宽度只有约 26 mm，实际纸箱宽 55 mm。沿目标方向能看到距离镜头约 5–9 cm 的夹爪部件，遮挡了纸箱。将腕部相机沿工具 X 轴侧移 90 mm，同步修改支架和碰撞模型，保留原有宽度和时效校验。定点复测三层纸箱的中心高度分别为 0.6644、0.8645、1.0646 m。B 架第二层实抓后高度达到 0.8950 m。

多货位排查时，先核对订单的货架、列号和对接标签，再查看 `ros2 param get /carton_localizer target_level`。该参数在进入视觉抓取后切换，定位器会清空上一层的稳定帧。最后对照 `/perception/carton_pose_stable` 和所选列的 `/rack_tags/tag_<编号>/reference_pose`。若层高异常，检查托板实际高度、点云裁剪范围和规划场景是否一致。

支架调整后，RMS 订单 RACK-C-L03-C03 导航、对接、视觉抓取均成功，纸箱高度从 1.065 m 升至 1.095 m，水平回撤约 118 mm。最终版定点复测 RACK-B-L01-C02，纸箱高度从 0.665 m 升至 0.695 m。27 个货位均已检查派单映射，未逐一进行实抓。
