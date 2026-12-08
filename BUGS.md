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

**代码位置**　[定位启动修复](https://github.com/sindog0/amr_system/commit/9bad4cc) · [Nav2 仿真时间和里程计修复](https://github.com/sindog0/amr_system/commit/2332f9b) · [EKF 参数](robot_client/ros2_ws/src/robots/wheeled/wheeled_simulation/config/ekf.yaml)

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

**代码位置**　[Gen3 行为树](robot_client/ros2_ws/src/robots/wheeled/wheeled_gen3_simulation/config/navigate_with_corner_recovery.xml) · [Gen3 导航参数](robot_client/ros2_ws/src/robots/wheeled/wheeled_gen3_simulation/config/navigation_overrides.yaml)

## 3. 车端已无任务，后台还显示上一单“导航执行中”

**现象**　页面持续显示旧单执行中，机器人实际上已经空闲。新任务还可能因为后台判定旧订单未结束而被拒绝。

**原因分析**　RMS 将订单存在 Node.js 进程内存的 `Map` 中。旧逻辑用 MQTT 回执推进订单状态，只为等待接单的订单设置了超时。一旦进入执行中，终态回执丢失或任务执行器重启，旧记录就一直留在执行中。机器人的普通在线心跳也无法确认某个订单是否还在执行。

**解决方案**　任务执行器每秒报告当前任务、最近一次结果或空闲。车端网关在 MQTT 设备状态中附带任务快照，RMS 按 `order_id` 对账。收到同一订单的终态就补齐结果。超过 5 秒无法确认时，页面显示等待车端确认。收到明确的车端快照，确认旧单已经不在执行时，将其标为中断并释放派单。没有任务快照时保留状态待确认，避免把通信中断当作任务已结束。

**验证**　用实际 RMS、MQTT Broker 和模拟 Nav2 执行任务，在导航中重启任务执行器。旧单转为 `interrupted`，下一单到达 Nav2。另验证了丢失终态回执时可从同一订单的快照恢复结果。

**代码位置**　[后台订单对账](rms_server/device/orders.mjs) · [车端 MQTT 快照](robot_client/ros2_ws/src/services/robot_agent/src/mqtt_bridge.cpp) · [任务执行器](robot_client/ros2_ws/src/services/robot_task_client/src/task_executor.cpp)

## 4. 仿真控制器重复加载，机器人启动后退出

**现象**　启动时控制器 spawner 先报 `Controller already loaded`，紧接着报 `Failed to configure controller`。其余车端节点随后被 launch 停止。

**原因分析**　日志表明 spawner 联系到的控制器管理器里已经有同名控制器。历史 launch 还存在一个具体错误：本应启动 `diff_drive_controller` 的 spawner 又传入了 `joint_state_broadcaster`。另一个需要排查的触发条件是先前的仿真实例退出不完整，旧控制器管理器仍在运行。

**解决方案**　更正 spawner 的目标名称。一键脚本启动前检查已存在的工厂世界和控制器管理器，依次等待世界、关节状态广播器和差速控制器就绪。退出时按进程组清理该脚本启动的 launch。

**验证**　后续 Gazebo 联调中控制器成功加载并进入 active，Gen3 仿真模型执行了两段导航。

**代码位置**　[重复加载修复](https://github.com/sindog0/amr_system/commit/9bad4cc) · [仿真一键启动脚本](robot_client/ros2_ws/src/simulation/scripts/start_simulation.sh)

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
