# Robot Agent MQTT 网关

C++ 节点 `mqtt_bridge` 通过 libmosquitto 发布 MQTT 5 消息，并订阅 ROS 2 电池、地图坐标下的 TF 和 Nav2 action 状态。仿真和真实机器人都可
使用同一个网关，分别使用自己的 ROS 时钟。MQTT 主题和消息格式见仓库
`protocols/mqtt_topics.yaml` 和 `protocols/schema/`。

## 本地联调

安装依赖并构建：

```bash
sudo apt install mosquitto mosquitto-clients pkg-config libmosquitto-dev nlohmann-json3-dev
source /opt/ros/jazzy/setup.bash
cd robot_client/ros2_ws
colcon build --symlink-install --packages-up-to robot_agent
```

若本机已有 broker 监听 1883，直接使用它。也可用 `mosquitto -p 18883` 启动仅供
本机联调的 broker。下面的示例使用这个端口。

从仓库根目录启动仿真：

```bash
MQTT_BROKER_HOST=127.0.0.1 MQTT_BROKER_PORT=18883 MQTT_ROBOT_ID=factory-amr-01 \
  ./robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_simulation.sh camera_rtsp:=false
```

最小后台使用命令行订阅。正常退出会收到 `online:false`，异常断开由 broker
发布遗嘱，检测到断开后才会送达。

```bash
mosquitto_sub -V mqttv5 -h 127.0.0.1 -p 18883 -v -q 1 \
  -t 'rms/robot/+/state' -t 'rms/robot/+/connection'
```

ROS 节点已在运行时，可以独立启动网关：

```bash
source robot_client/ros2_ws/install/setup.bash
ros2 launch robot_agent telemetry.launch.py broker_host:=127.0.0.1 broker_port:=18883 use_sim_time:=true
```

网关约每秒发送一次状态，状态消息在 broker 上保留 5 秒。定位或电池暂时不可用时
相应字段为 `null`。连接状态表示网关与 broker 的 MQTT 连接；后台应同时查看
状态时间戳。Nav2 字段表示最近一个导航目标的状态。

## 导航指令

网关订阅本车的 `rms/robot/{robot_id}/order`。命令需要唯一 `order_id` 和
`expires_at_ms`，坐标使用 `map`。网关将 MQTT 指令转交给 `/robot/tasks/submit`。
C++ 节点 `task_executor` 管理任务状态并调用 `/navigate_to_pose`，网关订阅
`/robot/tasks/status` 并在 `order/ack` 回复后台。启用接单时，
`telemetry.launch.py` 会一起启动任务执行器。
提交、取消和状态接口定义在 `common/robot_interfaces`。
同一进程内会对最近收到的指令去重。订单主题也接受带 `cancel_id` 的
`type: cancel` 请求，网关调用 `/robot/tasks/cancel`，再按执行器状态回传结果。
执行器超过 5 秒未确认活跃订单时，网关释放本地追踪。新请求仍由执行器判断
是否忙碌。重新收到有效的活跃任务状态时，网关恢复追踪。仿真一键脚本在探索模式将
`accept_orders` 置为 `false`，状态上报仍然可用。
