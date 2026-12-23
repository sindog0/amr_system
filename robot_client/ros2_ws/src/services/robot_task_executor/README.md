# 任务状态与故障事件

任务执行器负责任务生命周期和终态故障上报。普通导航、视觉抓取和仿真真值抓取共用这一套接口。修改过 ROS 消息和 Action 后必须重建并重启所有使用方。

```bash
cd ~/Desktop/robot_system/robot_client/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to robot_bringup
source install/setup.bash
```

## 观察任务

```bash
ros2 topic echo /robot/tasks/status
ros2 topic echo /robot/faults/events --qos-durability transient_local
```

分别在两个已加载工作空间的终端运行。状态每秒重复发布，任务失败只产生一次事件。故障发布端在进程存活期间缓存最近 50 条，重新订阅可能收到历史事件。用 task_id 关联任务。重复提交已结束的任务 ID 会返回原结果。重启后没有持久化记录。

- `state` 保留 WAITING_NAV_ACCEPT、NAVIGATING、DOCKING、PICKING 及原终态，兼容现有上层逻辑。
- `lifecycle` 从 IDLE 经 ACCEPTED 进入 RUNNING，最终为 SUCCEEDED、FAILED 或 CANCELED。取消期间为 CANCELING，Nav2 拒绝取消时回到 RUNNING。空闲时保留最后一个任务的终态。
- `step` 记录实际执行步骤。普通导航为 NAVIGATE，取货任务经过 NAVIGATE_TO_RACK、DOCK_TO_RACK、DETECT_OBJECT、PLAN_GRASP（视觉模式）、OPEN_GRIPPER、PRE_GRASP、APPROACH、GRASP、LIFT、RETREAT、VERIFY_GRASP。失败时保留所在步骤。
- `error_code` 是统一错误码。原始描述保留在 detail 中，Nav2 原始数值保留在 nav_error_code 中。severity 从 0 至 4 依次为信息、警告、错误、严重、紧急。本阶段仅对已接收任务的终态失败发布 L2 或 L3 事件。提交前拒绝通过服务 reason 返回，正常取消不报故障。
- RMS 的订单回执和状态快照都携带上述新增字段。RMS 的订单 status 与 ROS 任务的 lifecycle 分开记录。

## 当前分类

| 错误码 | 含义 |
|---|---|
| NAV_001 / 002 / 003 / 005 | 路径规划失败、无有效控制、无进展、超时 |
| NAV_007 / 008 / 009 / 999 | 起点占用、终点占用、目标被拒绝、其他导航失败 |
| DOCK_001 / 002 / 003 / 004 / 006 / 999 | 标签不可见、标签丢失、底盘未稳定或对齐超差、对接超时、标签选择失败、其他对接失败 |
| PER_005 / 007 / 008 | TF 错误、未取得有效联合观测、目标层或货位检查失败 |
| ARM_001 / 002 / 003 / 004 / 005 / 999 | IK 失败、规划失败、碰撞或腕部越界风险、关节状态不匹配、动作超时、其他操作失败 |
| GRIP_001 / 002 / 003 / 004 / 005 / 006 | 未抬起、开爪失败、夹爪动作失败、疑似失去夹持、夹持未确认、已有持物 |
| SYS_003 / 004 / 007 | 服务不可用或未返回有效结果、反馈过期或运动异常、控制器不可用或取消未确认 |

分类规则见 [fault_registry.cpp](src/fault_registry.cpp)。PER_007 可能由纸箱或货架标签任一观测缺失引起，不能单凭此码断定相机断线。L3 只表示上报等级，不触发自动重试或硬件急停。本阶段不实现后台告警中心、健康监控、自动恢复或人工暂停。
