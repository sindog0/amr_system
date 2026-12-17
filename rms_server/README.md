# RMS 浏览器监控

`rms_server/communication/` 订阅 MQTT 和验证协议消息。
`rms_server/api/` 提供 HTTP、`/ws` 实时状态和摄像头转发。
`rms_web/` 是静态浏览器页面。车端 C++ 网关继续通过普通 MQTT 5 连接 Broker。

## 一键本机联调

按下文的车端说明构建工作区并安装 RMS 依赖后，从仓库根目录运行：

```bash
./robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_rms_simulation.sh
```

脚本默认启动 Gen3 仿真、使用本机 MQTT 端口 18883，并在
<http://127.0.0.1:8080> 提供 RMS。已有可用的 Broker 会被复用。
按 Ctrl+C 会停止本次脚本启动的进程。可通过 `SIM_WITH_ARM=false` 使用普通底盘，
也可通过 `MQTT_BROKER_PORT`、`RMS_PORT` 和 `RMS_MAP_YAML` 覆盖联调配置。
脚本的命令行参数会传给仿真，例如 `camera_rtsp:=false`。

## 分别启动各组件

先按 [车端网关说明](../robot_client/ros2_ws/src/services/robot_agent/README.md)
安装和构建 `robot_agent`。服务端使用 Node.js 18+，摄像头转发需要 `ffmpeg`。
在仓库根目录执行 `npm ci --prefix rms_server`，然后在三个终端分别运行：

```bash
mosquitto -p 18883
```

```bash
RMS_MAP_YAML="$PWD/robot_client/ros2_ws/src/simulation/factory_world/maps/factory_map.yaml" \
  npm --prefix rms_server start
```

```bash
MQTT_BROKER_HOST=127.0.0.1 MQTT_BROKER_PORT=18883 \
  ./robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_simulation.sh
```

浏览器打开 <http://127.0.0.1:8080>，选择机器人，再点击「打开画面」。
服务端从 `RMS_MAP_YAML` 加载 ROS 占用地图。PGM 路径相对于 YAML 所在目录解析，
部署时可以将 YAML 和 PGM 放在独立目录。选用其他地图时，地图坐标和设施 ID 需要
与 `map/factory_layout.yaml` 匹配。

服务端默认只监听本机。可用 `RMS_PORT` 更改网页端口，
`RMS_MQTT_URL` 更改 Broker 地址，`RMS_RTSP_URL` 更改相机源（默认 `rtsp://127.0.0.1:8555/camera`），
`RMS_VIDEO_ROBOT_ID` 指定该相机对应的车。当前支持配置一路视频。
若只看状态，仿真命令可以加 `camera_rtsp:=false`。

页面使用现有工厂静态地图，地图标记适用于普通 AMCL 定位模式。
探索模式的实时 SLAM 地图需要新增地图传输，浏览器目前仍会显示预置地图。
RMS 将 RTSP 转换为通过 HTTP 传输的 MJPEG，打开画面才拉流，关闭后停止转码。
每个观看会话独立转码，适合本地验证。

## 工厂业务地图

`GET /api/map/business` 返回区域边界、货架、可导航站点和具体货位。
业务数据源为 `map/factory_layout.yaml`，坐标基于预置 `factory_map`。
货位 ID 形如 `RACK-B-L02-C03`，表示 B 架第 2 层、第 3 列。编号从下向上、
从西向东开始。每个货位有独立三维位置，并通过 `station_id` 引用底盘
的地面停靠位姿。任务应保存货位 ID，以精确标识取放位置。

普通导航时 A 架各货位共用东侧停靠点，B/C 架每列各有一个停靠点，同列各层共用。
`CHARGE-01` 定义充电停车参考位姿。区域和点位只提供业务语义，
对接、取放货和任务执行需要对应执行设备或流程。

## 设备状态与导航指令

普通定位模式下，在看板选择在线机器人和停靠站点或货位，点击「发送导航」。
也可以在 RMS 主机上调用 API：

```bash
curl -H 'Content-Type: application/json' \
  -d '{"robot_id":"factory-amr-01","slot_id":"RACK-B-L02-C03"}' \
  http://127.0.0.1:8080/api/orders
```

也可以用 `station_id` 替代 `slot_id`。HTTP 202 表示 RMS 已提交。用
`GET /api/orders/{order_id}` 查询接单、执行和结果，浏览器也会收到实时更新。
RMS 将业务 ID 解析为地图位姿，通过 MQTT QoS 2 下发非 retained 指令，有效期
15 秒。C++ 网关通过 ROS 服务把指令交给 `task_executor`，由它调用 Nav2。
网关把任务状态通过 `order/ack` 回传。货位指令的执行内容
是导航到该货位关联的底盘停靠点。探索模式拒绝后台指令，避免与自动探索争用 Nav2。

车辆每秒上报的 `state` 同时作为设备心跳。5 秒未收到有效状态时 RMS 显示离线，
暂停派单。车端 MQTT 遗嘱也可报告离线。MQTT Broker 断开时，RMS 将连接标记为未知。
订单保存在 RMS 的 Node.js 进程内存中，车端去重记录也保存在进程内存中。
任务执行器每秒报告当前任务或最后一次结果，网关将这份快照附在设备状态中。
RMS 根据订单 ID 对账，补收丢失的结果。超过 5 秒没有同一订单的确认时，
页面显示等待车端确认。若车端快照确认该订单已不在执行，订单结束为已中断。指令提交接口当前只接受 RMS 主机本地访问。

## 取消导航

订单进入已接单或导航执行中后，可以在看板点击「取消任务」，也可以调用：

```bash
curl -X POST -H 'Content-Type: application/json' \
  http://127.0.0.1:8080/api/orders/ORDER_ID/cancel
```

HTTP 202 表示 RMS 已接收取消请求。网关从同一个 MQTT 订单主题接收
`type: cancel`，调用 ROS 的 `/robot/tasks/cancel`。执行器等待 Nav2
最终结果后上报已取消、已到达或失败。取消请求的拒绝单独反馈，原导航任务
继续按其实际状态更新。提交与取消接口都只允许 RMS 主机本地访问。

## 导航并抓取

从仓库根目录执行 `PICK_MODE=vision ./robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_rms_simulation.sh`。等到抓取已就绪，选择货位 RACK-B-L01-C02 并点击「导航并抓取」，也可以调用以下接口。

```bash
curl -H 'Content-Type: application/json' \
  -d '{"robot_id":"factory-amr-01","type":"navigate_and_pick","slot_id":"RACK-B-L01-C02"}' \
  http://127.0.0.1:8080/api/orders
```

A、B、C 架各三层三列，共 27 个货位均可派发导航并抓取。每列有独立的预对接点，层号决定腕部点云的识别高度。以 B 架第二列为例，取货使用 PICK-B-C02 预对接点，普通导航仍使用 ACCESS-B-C02。执行中的 DOCKING 和 PICKING 分别表示视觉对接和抓取。VISION_PICK_GRIP_CONFIRMED 表示动作及夹爪反馈通过，未二次视觉复核。具体抓取方式由启动时的 PICK_MODE 决定，省略该变量会使用原仿真真值流程。

## 南侧搬运工位

在 RMS 的「搬运工位」选择 WS-01 装配、WS-02 质检、WS-03 包装或 WS-04 出库，点击「发送导航」。地图黄色圆点是小车停车目标，编号矩形是实体工作台。站点的 `pose` 是 Nav2 目标，`handover_surface` 是台面交接区中心，单位均为米。台面高 0.76 m，放置纸箱时还需要考虑物体半高和工具偏移。当前仅支持导航，不包含末端精确对接和自动放置。
