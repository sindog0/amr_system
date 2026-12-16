# factory_world

仿真「世界」与组合 launch。按 ADR-007：

- 这里放静态环境（地面、墙、箱子、灯光、world 级插件）；
- 不引用 application/services，也不复制机器人模型；
- 只启动世界和时钟桥接。由 `robot_bringup` 的脚本另行启动机器人。

## 目录

```
factory_world/
├── maps/factory_map.pgm|yaml     # ROS 2D 占据栅格（Nav2 用）
├── worlds/factory_map.sdf        # 由上面的地图自动生成的 Gazebo 世界
├── worlds/sim_demo.sdf           # 手工搭的演示世界（四面墙 + 箱子）
├── scripts/map_to_world.py       # PGM/YAML -> SDF 转换器
└── launch/factory_world.launch.py
```

## 为什么不能把 .pgm 直接丢给 Gazebo

`.pgm + .yaml` 是 **Nav2 / AMCL 用的二维占据栅格**，Gazebo 不认识这种格式。
要让 Gazebo 里也有同一张地图，需要把它变成三维几何。本包的做法：

```
occupied 像素 → 0.05 m × 0.05 m 的墙体盒子（高度 1.5 m）
```

同时保留 PGM/YAML 给 Nav2 的 `map_server` 使用。两边共用同一个 `origin`、
`resolution`，所以 **Gazebo 世界坐标 = ROS map 坐标**，AMCL 定位和仿真不会错位。

> 备选方案：把地图当贴图铺在地面（只能看、不能撞），或用 heightmap
> （墙会变成 5 cm 宽斜坡）。做导航仿真建议用这里的盒子方案。

## 生成 / 更新 Gazebo 世界

地图变了就重新生成：

```bash
cd robot_client/ros2_ws/src/simulation/factory_world
python3 scripts/map_to_world.py
# 可选参数：
#   --map-yaml maps/xxx.yaml
#   --output worlds/xxx.sdf
#   --wall-height 2.0
#   --unknown free|wall      # 未知区域（PGM 灰度 205）当空地还是墙
```

当前地图（403×286 px @ 0.05 m/px = 20.15×14.30 m，origin `[-10.049, -7.160]`）
生成了 **508 个墙体盒子**。脚本会先把每行占据像素做游程编码，再把上下相邻
且区间相同的游程合并，避免生成几万个盒子把 Gazebo 拖死。

## 启动

```bash
cd robot_client/ros2_ws
colcon build --symlink-install --packages-up-to factory_world
source install/setup.bash

# 默认就是 maps/factory_map.pgm 生成的世界
ros2 launch factory_world factory_world.launch.py

# 换回手工演示世界
ros2 launch factory_world factory_world.launch.py \
  world:=$(ros2 pkg prefix factory_world)/share/factory_world/worlds/sim_demo.sdf

# 指定初始位姿（map 坐标系；默认 (0,0) 离最近墙 2.15 m）
# 先关闭单独启动的世界并构建底盘与导航包
./src/bringup/robot_bringup/scripts/start_simulation.sh spawn_x:=2.0 spawn_y:=-1.0 spawn_yaw:=1.57
```

## world 里必须有的插件

```xml
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
  <render_engine>ogre2</render_engine>
</plugin>
<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
```

没有这两个插件，URDF 里的 lidar/camera/IMU 不会产生任何数据。生成脚本
和 `sim_demo.sdf` 都包含它们。

## 已知边界

- 地图是二维的：墙体只有一层盒子，没有门框高度、货架分层等三维细节。
- 未知区域默认当空地；如果地图边缘有未建图区域，机器人可能开出去。
- 目前假设 YAML 的 `origin` 只有平移（yaw=0）；当前地图满足。若以后
  yaw≠0，脚本会告警，需要先扩展坐标变换。
- 地图与 Nav2 的 `map_server` 用同一份 yaml；接 Nav2 时把
  `maps/factory_map.yaml` 传给 map_server 即可。

## 车载相机 RTSP

在 Ubuntu 上先安装视频依赖，再构建更新后的轮式仿真包：

```bash
sudo apt install pkg-config libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  libgstrtspserver-1.0-dev gstreamer1.0-plugins-ugly
cd robot_client/ros2_ws
colcon build --symlink-install --packages-up-to wheeled_gazebo factory_world wheeled_navigation
```

从仓库根目录启动仿真。RTSP 服务默认监听本机，后台与仿真分机部署时，
通过 `camera_rtsp_address:=0.0.0.0` 开放监听，并在后台 URL 中填写仿真主机地址。

```bash
./robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_simulation.sh camera_rtsp_address:=0.0.0.0
```

后台用 RTSP 客户端打开 `rtsp://<仿真主机IP>:8555/camera`。流使用 H.264
编码与 RTP 封装，客户端可选择 RTP over RTSP/TCP。用 VLC 的「打开网络串流」
也可以直接查看；浏览器后台页面需要由服务端将 RTSP 转成浏览器支持的媒体流。

ROS 2 图像输入为 `/camera/image_raw`。可用 `camera_rtsp_port:=8556` 修改端口，
用 `camera_rtsp:=false` 关闭 RTSP 服务。

### 用 MQTT 发现摄像头

C++ 节点 `camera_rtsp` 负责视频。机器人侧的 RMS/MQTT 网关负责发布流描述，
后台先通过 MQTT 获取地址，再用 RTSP 拉流。视频帧走 RTP。主题在仓库的
`protocols/mqtt_topics.yaml` 中定义为 `rms/robot/{robot_id}/camera/stream`，
使用 QoS 1 和 retained。网关应填后台能访问的主机地址，并结合已有的
`rms/robot/{robot_id}/connection` 在线状态判断是否打开视频。停用摄像头时，
网关可以发布空的 retained 消息清除描述。

仓库目前没有运行中的 RMS/MQTT 网关。已有 broker 时，可以分别用 MQTT 5
命令行客户端验证后台订阅和机器人侧发布。下面的 IP 和机器人 ID 是示例：

```bash
# 后台订阅
mosquitto_sub -V mqttv5 -h BROKER_HOST -q 1 -t 'rms/robot/+/camera/stream'

# 机器人侧发布流描述
mosquitto_pub -V mqttv5 -h BROKER_HOST -q 1 -r \
  -t 'rms/robot/factory-amr-01/camera/stream' \
  -m '{"url":"rtsp://192.0.2.10:8555/camera","codec":"h264","transport":"rtp"}'
```

## 重新生成厂房场景

默认工厂世界的碰撞体来自导航地图，厂房梁、灯具和地面标线由生成器添加为视觉对象。
从仓库根目录重新生成：

```bash
python3 robot_client/ros2_ws/src/simulation/factory_world/scripts/map_to_world.py --factory-interior --wall-height 3
```

## Gen3 货架取放场景

默认世界包含三组钢制货架。层板和立柱各有独立碰撞体，底部挡板与导航地图中的占地轮廓对齐。三层托板上表面分别高 0.63、0.83、1.03 m。每层三列，各有一件 55 × 90 × 70 mm、0.09 kg 的纸盒。为给 A 架前两列留出机器人对接通道，仿真地图和世界同步清除了原先的孤立障碍。生成器需要支持 ArUco 的 OpenCV。纸箱均为带碰撞体、质量和惯量的独立动态模型。

首次取放可从 B 架正中开始。现有站点 `ACCESS-B-C02` 的底盘位姿为 `(-1.499, 4.490, 1.571)`（x、y、yaw），面对货架。目标模型 `rack_b_l01_c02` 的初始中心为 `(-1.499, 5.420, 0.666)` m，夹爪沿世界 X 方向闭合时对应纸盒的 55 mm 边。

Gazebo 在物理仿真中处理纸箱和货架的接触。使用 MoveIt 规划避障前，需要将货架和目标货物加入 Planning Scene。

## 前沿探索建图

先在 `robot_client/ros2_ws` 中加载 ROS 2 环境并运行
`colcon build --symlink-install --packages-select wheeled_navigation`。
再从仓库根目录启动。探索会在 Nav2 和 SLAM 地图就绪后自动向底盘发送导航目标。

```bash
SIM_EXPLORE=true SIM_EXPLORE_SAVE_PATH="$PWD/explored_factory" \
  ./robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_simulation.sh camera_rtsp:=false
```

探索模式用 SLAM Toolbox 发布动态 `/map` 和 `map → odom`。EKF 继续发布
`odom → base_footprint`，Nav2 执行探索节点提交的目标。RViz 用于观察地图扩展，
探索期间应避免同时用 Nav2 Goal 手动发送目标。
探索节点在 SLAM 地图上识别前沿，再从 Nav2 获取全局代价地图，以距离和栅格代价
的累计值选目标。未知、致命和内切障碍格不可通过，贴近障碍的可通行格会增加代价。


当没有可用前沿时，节点通过 Nav2 地图写盘接口保存最近收到的 SLAM 地图。保存路径是文件名前缀，
父目录需已存在，会生成 `.pgm` 和 `.yaml`。如果剩余前沿都无法导航，保存的是
当前已探索地图，仍可能包含未知区域。探索节点结束后可在 RViz 继续查看地图。
默认启动模式仍用于既有地图的 AMCL 定位。

## 仿真电池

仿真启动后，`/battery_state` 以 1 Hz 发布 `sensor_msgs/msg/BatteryState`。
`percentage` 为 0 到 1，`charge` 和 `capacity` 单位是 Ah。电池模型使用仿真时间，
默认容量 20 Ah、标称电压 24 V，待机电流 0.6 A，行驶或转动时 3 A。

从仓库根目录启动时，可用 `battery_initial_percentage:=0.4` 从 40% 电量开始。
查看一次最新电量：

```bash
ros2 topic echo /battery_state --once --field percentage --qos-durability transient_local
```

## 车载机械臂仿真

从仓库根目录运行：

```bash
SIM_WITH_ARM=true ./robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_simulation.sh
```

机械臂版通过 `wheeled_arm_gazebo.launch.py` 加载
`wheeled_robot_with_arm.sim.urdf.xacro`，并启动独立的 `arm_controller`。
它复用原底盘、轮控和传感器。普通仿真使用同一个脚本，不设置 `SIM_WITH_ARM`。
切换模型前先结束上一次仿真。

机械臂提供四个位置关节，可通过
`/arm_controller/follow_joint_trajectory` 发送仿真关节轨迹。
夹爪目前为固定模型，尚未加入抓取动作或 MoveIt 规划。
