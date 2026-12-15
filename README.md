# robot_system — 工业移动机器人调度管理与自主作业系统

异构车队：**轮式 AMR 负责物料配送**，**四足机器人负责巡检**，由统一 RMS 调度管理。

- 机器人端：ROS 2（Jazzy/Humble）+ 嵌入式 Linux
- 管理服务端：RMS（设备/车队/任务/调度/交通/地图/充电/通信）
- Web 平台：监控与运维
- 通信协议单一来源，两侧代码生成

## 架构总览

```
robot_client ──MQTT──▶ rms_server ──HTTP/WS──▶ rms_web
     ▲                     │
     └──── protocols ──────┴── (单一 schema 来源)
```

## 本地浏览器监控

见 [RMS 浏览器监控启动说明](rms_server/README.md)。

## 启动 Gen3 仿真

在仓库根目录运行。首次安装请先按 [Gen3 模型说明](robot_client/ros2_ws/src/simulation/wheeled_gen3_gazebo/README.md) 准备厂商模型。

```bash
cd robot_client/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to robot_bringup
source install/setup.bash
SIM_WITH_ARM=gen3 ./src/bringup/robot_bringup/scripts/start_simulation.sh
```

启动脚本统一放在 `src/bringup/robot_bringup/scripts/`，旧路径 `src/simulation/scripts` 是兼容链接。
仿真使用 `wheeled_localization` 的 EKF，参数见 [ekf.yaml](robot_client/ros2_ws/src/robots/wheeled/wheeled_localization/config/ekf.yaml)。
单独启动 EKF 默认使用系统时间，仿真入口会传入 `use_sim_time:=true`。

## 目录结构

```
robot_system/
├── robot_client/ros2_ws/src/
│   ├── bringup/robot_bringup/      # 一键启动脚本和任务栈 launch
│   ├── common/robot_interfaces/    # msg、srv、action
│   ├── robots/wheeled/
│   │   ├── wheeled_description/    # 本体模型
│   │   ├── wheeled_localization/   # 轮速和 IMU 融合
│   │   ├── wheeled_navigation/     # AMCL、Nav2 和探索
│   │   └── wheeled_gen3_moveit_config/
│   ├── perception/                 # AprilTag 检测、纸箱三维定位
│   ├── manipulation/               # MoveIt 抓取执行
│   ├── services/                   # MQTT、诊断、派单、任务执行
│   └── simulation/
│       ├── factory_world/          # 工厂世界与地图
│       ├── wheeled_gazebo/         # 底盘、四轴样车、传感器及桥接
│       ├── wheeled_gen3_gazebo/    # Gen3、夹爪及腕部相机
│       └── robot_sim_evaluation/   # 仿真位姿、碰撞场景及离架验证
│
├── rms_server/                     # 服务端按业务域切分
│   ├── api/                        # REST/WS 网关
│   ├── device/                     # 注册/心跳/连接生命周期
│   ├── fleet/                      # 车队注册表/能力/状态聚合
│   ├── task/                       # 任务生命周期/模板
│   ├── dispatch/                   # 能力匹配派单
│   ├── traffic/                    # 路网/资源锁/死锁规避
│   ├── map/                        # 地图版本/区域/拓扑
│   ├── charging/                   # 电量策略/充电调度
│   ├── scheduler/                  # 顶层编排
│   ├── communication/              # 与机器人传输
│   ├── persistence/                # 仓储 + 迁移
│   ├── common/                     # 配置/日志/错误码
│   └── observability/              # 指标/告警/审计
│
├── rms_web/src/                    # api/views/components/stores/router
├── protocols/                      # schema(单一来源)/codegen/VERSION
├── deploy/                         # robot(systemd/OTA)/server/monitoring/provisioning
├── scripts/
├── tests/                          # integration/e2e/hil/fleet_sim/perf
├── vendor/                         # 原厂参考代码：只读不改
└── docs/                           # architecture/dependency-rules/capability-model/adr
```

## 三条铁律

1. **依赖方向单一**：`common` 最底层；`robots/*` 永不依赖 `application/*` 与 `services/*`；跨层只能经 `robot_abstraction`。详见 [docs/dependency-rules.md](docs/dependency-rules.md)。
2. **协议单一来源**：所有跨进程/跨机器通信从 `protocols/schema` 生成，`robot_interfaces` 只放进程内 ROS 消息。
3. **应用即插件**：业务差异以行为树子树表达，不 fork 执行引擎。

## 文档

- [架构决策与理由](docs/architecture.md)
- [依赖规则](docs/dependency-rules.md)
- [异构能力模型与派单](docs/capability-model.md)

## 下一步

```bash
cd robot_client/ros2_ws/src
ros2 pkg create --build-type ament_cmake robot_interfaces ...
# 先打通：robot_interfaces → robot_abstraction → 一个平台 hardware → robot_communication → rms_server
```
