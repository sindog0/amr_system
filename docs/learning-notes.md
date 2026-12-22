# 项目学习笔记

[下次 AI 会话提示词](next-session.md) · 最新学习进度见本文末尾。

## 第 1 课 · 从一键启动脚本学 Bash

**阅读进度**　已读到 [start_rms_simulation.sh 第 16 行](../robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_rms_simulation.sh#L16)，下次从第 18 行的端口校验继续。

### 1. 一条启动命令启动了什么

从仓库根目录运行下面的命令会实际启动仿真。后面的 Bash 练习可以单独做，无需启动机器人。

```bash
cd ~/Desktop/robot_system
PICK_MODE=vision ./robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_rms_simulation.sh
```

`PICK_MODE=vision` 为这次命令及其子进程选择视觉抓取。脚本的主要调用关系如下。

```text
start_rms_simulation.sh
├── 启动或复用 Mosquitto，负责 MQTT 消息传递
├── Node.js 运行 rms_server/api/server.mjs，提供 RMS 后台
└── start_simulation.sh
    ├── factory_world.launch.py        Gazebo 工厂和仿真时钟桥接
    ├── wheeled_gen3_gazebo.launch.py  机器人、控制器和传感器
    ├── localization.launch.py         定位
    ├── navigation.launch.py           Nav2 导航
    ├── gen3_tasks.launch.py           AprilTag 对接、MoveIt 及抓取
    └── telemetry.launch.py            MQTT 网关、任务执行器
```

想追踪 `PICK_MODE` 的去向，可以在 [start_simulation.sh](../robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_simulation.sh) 搜索 `pick_mode=`。

### 2. 第 4～5 行 · 为什么连续返回六级目录

```bash
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
repo_dir="$(cd -- "$script_dir/../../../../../.." && pwd -P)"
```

从最内层开始读。Bash 用 `${BASH_SOURCE[0]}` 取得当前脚本路径，`dirname` 去掉文件名，`cd` 进入脚本目录。`&&` 表示前一步成功才执行下一步，`pwd -P` 输出解析符号链接后的物理路径。`$(...)` 取出命令的标准输出，赋给变量。这里的 `cd` 在子 Shell 中执行，不会改变调用者所在的目录。

`..` 表示上一级目录。从脚本目录往上数六级，正好回到仓库根目录。

```text
scripts → robot_bringup → bringup → src → ros2_ws → robot_client → robot_system
```

在这台电脑上，`repo_dir` 为 `/home/u1616/Desktop/robot_system`。只要仓库内部目录结构不变，换用户名或移动仓库也能找到根目录。

### 3. 第 6～9 行 · 环境变量和默认值

```bash
broker_port="${MQTT_BROKER_PORT:-18883}"
http_port="${RMS_PORT:-8080}"
map_yaml="${RMS_MAP_YAML:-$repo_dir/robot_client/ros2_ws/src/simulation/factory_world/maps/factory_map.yaml}"
rms_url="http://127.0.0.1:$http_port"
```

`${变量名:-默认值}` 在变量未设置或为空时使用默认值，变量有值时使用该值。这个写法本身不会给原变量赋值。

下面的练习在子 Shell 内运行，不会改变当前终端的配置。

```bash
(
  unset RMS_PORT
  echo "${RMS_PORT:-8080}"  # 8080
  RMS_PORT=9000
  echo "${RMS_PORT:-8080}"  # 9000
)
```

启动时在命令前加 `MQTT_BROKER_PORT=1883 RMS_PORT=9000` 就能临时换端口。用 `RMS_MAP_YAML=/home/u1616/test_map.yaml` 可以指定 RMS 地图。新地图需要满足 RMS 的业务配置要求，Nav2 地图和 Gazebo 世界也要另外保持一致。

`127.0.0.1` 是当前设备的回环地址。手机访问它会连接手机本身。即使在同一 WiFi 下，手机访问电脑仍需要电脑的局域网 IP、服务监听对应接口，并且防火墙允许连接。当前 RMS 脚本默认仅监听本机。

### 4. 地图插课 · 栅格和米怎么换算

[factory_map.pgm](../robot_client/ros2_ws/src/simulation/factory_world/maps/factory_map.pgm) 保存像素。[factory_map.yaml](../robot_client/ros2_ws/src/simulation/factory_world/maps/factory_map.yaml) 描述如何解释像素。ROS 2 的 map_server 加载地图并发布到 `/map`，AMCL、Nav2 和 RViz2 都可以使用它。

| 参数 | 本项目中的含义 |
|---|---|
| `image: factory_map.pgm` | 地图图片路径 |
| `mode: trinary` | 将栅格分成占用、空闲和未知三类 |
| `negate: 0` | 不反转黑白，深色表示较高的占用概率 |
| `occupied_thresh: 0.65` | 占用概率高于此值为障碍物 |
| `free_thresh: 0.196` | 占用概率低于此值为空闲，其余未判定区域为未知 |
| `resolution: 0.050` | 一个栅格边长 0.05 米，沿坐标轴走 1 米经过 20 格 |
| `origin: [-10.049, -7.160, 0]` | 栅格地图左下角在 map 坐标系中的 X、Y 和偏航角，单位为米、米、弧度 |

**先分清两个原点。** 可以想象把一张 10 × 10 米的平面图放在坐标纸上。`origin` 决定图的左下角放在哪里、图转多少角度。

| origin | 坐标纸上的 (0, 0) 落在图的哪里 |
|---|---|
| `[-5, -5, 0]` | 图的中心 |
| `[0, 0, 0]` | 图的左下角 |

本项目图片有 403 × 286 个像素，对应 20.15 × 14.30 米。地图范围为 X 从 −10.049 到 10.101 米，Y 从 −7.160 到 7.140 米。如果 Gazebo 世界与 map 对齐，出生点 (0, 0) 就在地图中心附近。

当偏航角为 0、栅格索引从左下角的 0 开始时，按下式计算。

```text
栅格左下角 X = origin_x + grid_x × resolution
栅格左下角 Y = origin_y + grid_y × resolution
栅格中心坐标 = 对应左下角坐标 + 半个栅格边长（两个轴分别加）

grid_x = floor((X - origin_x) / resolution)
grid_y = floor((Y - origin_y) / resolution)
```

例如栅格 (100, 200) 的左下角为 (−5.049, 2.840) 米，中心为 (−5.024, 2.865) 米。反过来，若 `origin=[-5,-5,0]`，分辨率为 0.1 米，坐标 (0, 0) 对应栅格 (50, 50)。

注意 PGM 图片行号从上往下数。读取图片第 row 行时，要转换为 `grid_y = 图片高度 - 1 - row`。

### 5. 第 11～16 行 · 检查依赖和退出状态

```bash
for command in node curl ss mosquitto_sub timeout; do
    if ! command -v "$command" >/dev/null; then
        echo "启动联调缺少命令 $command。" >&2
        exit 1
    fi
done
```

循环逐个检查 Node.js、HTTP 请求工具、端口查看工具、MQTT 订阅客户端和超时工具。提前发现依赖缺失，可以避免启动一半才报错。

- `command -v` 检查当前 Shell 能否找到命令，通常输出路径或定义。
- `$?` 表示上一条命令的退出状态。0 表示成功，非 0 表示失败。要紧接着查看，否则会被下一条命令覆盖。
- `!` 对命令的成功或失败取反，所以找不到命令时才进入 if 分支。
- `exit 1` 让脚本以失败状态退出。在交互式终端直接执行它会退出当前 Shell。

```bash
command -v node
echo $?
command -v abcdefg
echo $?
```

### 6. 重定向 · 为什么需要 &

| 文件描述符 | 名称 | 通常连接到 |
|---|---|---|
| 0 | stdin，标准输入 | 键盘 |
| 1 | stdout，标准输出 | 终端，类似 C++ 的 std::cout |
| 2 | stderr，标准错误 | 终端，类似 C++ 的 std::cerr |

`>` 指定输出去向，左边省略编号时默认是 1。**在 `2>&1` 这种写法里，`&` 表示后面的数字引用已有文件描述符。**

| 写法 | 效果 |
|---|---|
| `> 2` | 把标准输出写进名为 2 的文件 |
| `>&2` 或 `1>&2` | 把标准输出送到标准错误当前的去向 |
| `2> error.log` | 把标准错误写进文件 |
| `>/dev/null` | 丢弃标准输出，仍能看到错误 |
| `2>/dev/null` | 丢弃标准错误，不改变命令的退出状态 |
| `> output.log 2>&1` | 标准输出和标准错误都写入 output.log |
| `2>&1 > output.log` | 标准错误先复制标准输出原来的去向，只有标准输出写入文件 |

**为什么顺序有影响？** Bash 从左到右处理重定向。`2>&1` 复制的是执行到这一刻时 1 的去向。之后单独改变 1，2 不会跟着变。另一个易错点是 `>` 会覆盖文件，追加请用 `>>`。

#### 动手实验

在 Bash 中运行，先猜输出再对照结果。实验使用新建的临时目录，不启动仿真。

```bash
(
  cd "$(mktemp -d)" || exit 1
  demo_output() {
    echo "正常信息"
    echo "错误信息" >&2
  }

  demo_output > both.log 2>&1
  cat both.log                # 能看到两行

  demo_output 2>&1 > normal.log  # 错误信息仍出现在终端
  cat normal.log                 # 只有正常信息

  ls ./missing 2>/dev/null
  echo $?                     # 看不到报错，但状态仍为非零
)
```

**上次思考题的答案**　启动脚本后加上 `> output.log 2>&1`，脚本的标准输出和标准错误都会写进同一个文件。子进程如果自行设置了重定向，则按自己的设置输出。

### 下次阅读前自测

1. 为什么脚本要从 `BASH_SOURCE[0]` 获取路径？直接使用 `pwd` 会有什么问题？
2. 为什么依赖检查里既有 `>/dev/null`，又有 `>&2`？它们分别作用于哪条命令？
3. 如果希望把正常信息和错误信息分别追加到两个文件，应该怎么写？

### 7. 第 18～23 行 · 启动前的端口校验

脚本依次检查 MQTT Broker 和 RMS HTTP 端口，发现无效配置就报错退出。格式、数值范围、两个服务是否同端口、端口是否已有进程监听，是四个不同的问题。后两项由脚本后续代码处理。

**易错点**　第一次把 123456 也算作匹配。首位 1～9，后面最多再跟 4 位，总计最多 5 位。65536 能通过格式检查，但超过 65535。去掉首尾锚点后，字符串中间的数字也可能匹配。

**阅读进度**　已完成第 18～23 行，正在讨论第 25～28 行的 RMS 地图可读性检查。

### 8. 第 25～28 行 · RMS 地图检查

已正确判断 PGM 被删除时的执行顺序。只要 YAML 仍可读，脚本的 -r 检查就会通过。后台启动时，[loadOccupancyMap](../rms_server/map/occupancy-map.mjs) 解析 YAML，再相对 YAML 所在目录读取 image 指向的 PGM。文件缺失会导致后台启动失败。

**易混点**　曾认为没有完整栅格地图就无法派单。当前 RMS 启动依赖栅格地图，网页用它显示位置。派单时则从业务站点取得目标位姿，并附上坐标系。

**阅读进度**　已完成第 25～28 行，接下来阅读第 29～32 行的 RMS 依赖检查。

### 9. 第 29～32 行 · RMS 依赖检查

第 11 行检查 node 命令，第 29 行用 `-d` 检查 node_modules 目录。实测空目录也返回 0。易错点是把目录存在理解为依赖齐全。后台加载 server.mjs 时需要能找到 ws。与 YAML 可读但 PGM 缺失类似，外层检查通过仍可能在加载时失败。

在项目根目录可用 `npm --prefix rms_server ci` 安装依赖。脚本中的 repo_dir 由脚本设置，直接在终端输入单引号包围的变量名不会展开。

**阅读进度**　已讲到第 32 行，待复述目录检查与依赖加载的区别。接下来从第 34 行 port_in_use 继续。

**阶段复述完成**　已理解启动前检查只能验证部分必要条件。即使检查通过，代码错误或依赖加载失败仍可能让服务不可用。启动后还要从客户端角度验证服务能否响应。下一步阅读第 34～36 行的端口占用检测。

### 10. 第 34～36 行 · 端口占用

port_in_use 用 ss 查询指定 TCP 端口是否有监听者。已能独立说明端口被占用无法证明服务身份，还要验证实际功能。开发时曾倾向直接重启以刷新配置，需先确认进程归属和其他客户端的使用情况。脚本探测成功就复用 Broker，探测失败且端口被占用时退出。

**阅读进度**　已完成第 34～36 行，接下来阅读第 38～41 行 broker_ready。

### 11. 第 38～41 行 · MQTT 就绪探测

-E 让客户端收到订阅确认后退出，timeout 2 限制探测时间。易错点是以为去掉 -E 只是等待机器人消息。普通订阅收到消息后也会继续监听，直到超时仍可能使探测失败。此时本次仿真尚未启动。

已理解 + 是单层通配符，机器人数量增加时无需逐台写订阅。已读到第 41 行，下一段为第 43 行 wait_ready。

### 12. 第 43～54 行 · 等待服务就绪

wait_ready 用于新启动的 Broker 和 RMS。探测失败时检查进程和截止时间，允许重试时休眠 0.2 秒。15 秒是检查截止时间的依据，单次探测可能跨过截止时间。探测成功后，第 53 行再次检查所启动的进程。

易错点是把 kill -0 理解成终止进程。它只检查进程是否存在及发送信号的权限。已能提出死锁假设，但进程存在、端口监听、订阅探测失败只能说明本次探测未成功，无法独立确认死锁。port_in_use 在 wait_ready 外调用。

**阅读进度**　已读到第 54 行，下一段为第 56～58 行 rms_ready。

### 13. 第 56～58 行 · RMS 就绪检测

已正确判断 HTTP 配置接口可用时，MQTT 断连仍会影响派单。server.mjs 在启动时准备 /api/config 的响应，rms_ready 用 curl 请求它，单次最多等待 2 秒。易混点是把单个接口可用等同于派单链路可用。派单还需要 telemetry.mjs 通过 Broker 发布订单。

**阅读进度**　已完成第 56～58 行，接下来阅读第 60～67 行的端口检查。

### 14. 第 60～67 行 · 端口冲突与复用策略

已能从开发时业务代码变更解释复用旧 RMS 的风险。脚本拒绝已被监听的 HTTP 端口，也拒绝 HTTP 与 MQTT 使用相同端口。容易忽略的是，即使代码没变，旧 RMS 也可能使用不同地图或 Broker 地址。Broker 通过订阅探测后可复用，但探测不能保证所有配置符合预期。

**阅读进度**　已完成第 67 行，接下来阅读第 69～82 行的子进程管理与退出清理。

### 15. 第 69～79 行 · 倒序清理

已理解关闭顺序取决于模块依赖。这里是运行时依赖，区别于类继承。脚本倒序向记录的子进程发送 TERM 并逐个等待。复用的 Broker 不在数组里。车端 mqtt_bridge.cpp 第 176～180 行在连接仍有效时尝试发布离线状态并等待确认。先关 Broker 可能导致离线通知失败，不能据此断定本地资源泄漏。

**阅读进度**　已讨论 cleanup，第 80～82 行将解释谁触发清理。

### 16. 第 80～82 行 · 退出时触发清理

能判断 RMS 启动失败后会执行清理。易错点是认为启动失败会产生 INT 或 TERM。第 103 行单独调用 wait_ready，返回 1 时第 2 行的 set -e 使脚本退出，EXIT 触发 cleanup。实验中只打印 EXIT，退出码为 1。脚本向自己启动并记录的 Broker 发送 TERM，复用的 Broker 不受影响。

**阅读进度**　已读到第 82 行，下一段从第 84 行的 Broker 复用与启动分支继续。

**复盘进程归属**　已正确判断手动启动、被脚本复用的 Broker 不会被 cleanup 关闭。第 95～96 行脚本自己启动 Broker 后立即记录 PID，早于就绪检测。复用分支跳过这两行。是否清理取决于本次记录的 PID，与启动次数无关。

### 17. 第 84～98 行 · 启动或复用 Broker

已能用终端逐条执行命令解释前台等待。去掉 & 后，脚本会等待前台 Mosquitto 退出。保留 & 后，脚本可立即记录 $!，再用 wait_ready 确认服务就绪。后台启动本身不保证服务可用。

**阅读进度**　已完成第 98 行，接下来阅读第 100～104 行 RMS 启动。

### 18. 第 100～104 行 · 启动 RMS 后台

已判断仅让另一台电脑访问网页时，通常可保留 HTTP 端口和本机 MQTT 地址。RMS_HOST 控制后台监听哪些本机地址，远程访问还取决于网络和防火墙。RMS_MQTT_URL 指定 RMS 后台要连接的 Broker，浏览器通过 HTTP 和 WebSocket 访问 RMS。车端另有自己的 Broker 连接参数。

**阅读进度**　已完成第 104 行，接下来阅读第 106～108 行机器人仿真启动。

### 19. 第 106～108 行 · 仿真启动与参数透传

已理解 RMS 和车端需要接入同一消息网络，彼此独立且未互联的 Broker 无法传递双方消息。已能指出重复维护参数会增大耦合。"$@" 保留每个位置参数的边界，外层脚本无需逐项声明仿真参数。start_simulation.sh 第 168 行继续向 start_launch 传参。透传不保证两层参数相同，也不保证底层支持任意参数。

**阅读进度**　已完成第 108 行，接下来阅读第 110 行 wait -n。

### 20. 第 110 行 · 运行期监控与退出顺序

已正确判断本次脚本启动的 Broker 和仿真会被请求停止。易错点是把 cleanup 放在 wait -n 之前。正常运行时脚本已经在 wait -n 等待。RMS 异常退出后，wait -n 返回非零，set -e 使脚本进入退出流程，EXIT 触发 cleanup，清理后以原状态码退出。即使子进程正常退出，wait -n 返回 0，脚本也会因到达末尾触发 EXIT。

**阅读进度**　已读完 start_rms_simulation.sh。下一阶段从同目录的 start_simulation.sh 开始，先看仿真启动主线。

**阶段复盘**　提出单独重启 RMS，恢复后同步车端任务状态。需区分进程重启、任务能否离线继续和订单对账。BUGS.md 第 3 条记录了利用车端快照按 order_id 补齐已知订单结果的机制。仍需考虑 RMS 重启后如何找回原先的订单，以及多车共用通道时通行授权是否有效。

**恢复方案**　已独立提出用数据库持久化订单。RMS 重启后先找回未完成订单，再按 order_id 与车端快照对账。数据库保留的是最后一次写入的状态，停机期间的实际执行结果仍需核实。第一阶段完成。

## 第 2 课 · 机器人仿真启动

### 1. 从启动入口追到机器人模型

[外层 RMS 脚本](../robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_rms_simulation.sh)默认传入 `SIM_WITH_ARM=gen3` 和 `PICK_MODE=vision`。手动设置 `PICK_MODE=simulation` 可以用仿真真值做对照，帮助排查视觉定位问题。

[内层仿真脚本](../robot_client/ros2_ws/src/bringup/robot_bringup/scripts/start_simulation.sh)独立运行时默认使用纯底盘。曾尝试把内层默认模式改为 vision，结果会触发 Gen3 和 EKF 的前置检查。最终把视觉默认值放在 RMS 入口，保留内层通用默认值。

- 脚本先检查依赖和旧节点，再等 Gazebo 创建服务就绪，生成机器人，等待底盘控制器激活，然后启动定位、导航和抓取。两个任务执行器各自维护忙闲状态，无法靠单个进程里的 BUSY 判断互相排斥。
- 当前 EKF 使用轮速里程计的前向速度和 IMU 的偏航角速度。直线打滑时仍可能积累位置误差。
- 普通底盘和 Gen3 重载底盘的 Nav2 轮廓分别约为 0.36 × 0.29 m 和 0.80 × 0.67 m。运输时要检查机械臂与货物是否超出轮廓。动态扩展轮廓是讨论过的方案。
- 定点测试固定初始位姿，省去导航时间，也减少停车误差对视觉测试的影响。

### 2. 容易混淆的三个操作

| 操作 | 实际效果 |
|---|---|
| `export` | 让后续子进程继承变量。子进程修改自己的副本不会改变父进程。即使在同一终端，`bash -c` 也会启动子进程。 |
| `source install/setup.bash` | 在当前 Shell 加载工作空间环境，不能把修改过的资源复制到 install。 |
| `colcon build --symlink-install` | 已链接的资源可直接反映源码修改。修改 C++ 后仍需编译和链接，才能更新可执行文件。 |

### 3. Gen3 启动文件

[Gen3 launch](../robot_client/ros2_ws/src/simulation/wheeled_gen3_gazebo/launch/wheeled_gen3_gazebo.launch.py) 展开 Xacro，把夹爪指尖的碰撞网格简化为长方体，再通过 model_xml 复用公共启动文件。外观模型保持原样。

- MoveIt 规划轨迹并管理执行。ros2_control 控制器通过硬件接口驱动关节。规划成功但机械臂没动时，先确认是否发出执行请求，再查控制器、轨迹 Action 和关节反馈。
- 腕部相机通过 ros_gz_bridge 向 ROS 2 提供图像、相机参数和点云。lazy 模式按订阅需求桥接，减少不必要的转换和传输。

## 第 3 课 · 从腕部点云定位纸箱

[carton_localizer.cpp](../robot_client/ros2_ws/src/perception/robot_pose_estimation/src/carton_localizer.cpp#L44) 订阅 `/wrist_camera/points`。回调只缓存最近 5 帧，每隔 100 ms 的墙钟定时器调用一次 `process()`。这样可以限制处理频率，也给稍晚到达的关节 TF 留出时间。

点云年龄由节点当前时间减去采集时间得到。仿真时应统一时间基准。腕部相机会随关节移动，查询 TF 时要使用采集时刻的位姿。

**当前进度**　已读到 `process()` 开头的逆序遍历、`stamp` 和 `age`。下一题尚未回答。

**为什么优先尝试最新一帧，而不按先进先出（FIFO）处理？** 回答后继续看时间有效性检查、TF 查询失败后的处理和队列清理。

### 第 3 课进度 · 点云时间与 TF

已理解优先尝试最新帧的原因。正常传输延迟会使 age 增大。小幅负值可能是仿真时钟更新稍晚。查询腕部相机到车底的 TF 要用点云采集时刻，避免把运动后的相机位姿套到旧数据上。若最新帧 E 查不到 TF 而 D 成功，则删除 D 及更早的帧，保留 E 等待下一轮。

已讲到 carton_localizer.cpp 第 83 行。pending_ 缓存原始点云，PoseFilter 的 window_ 保存纸箱检测位姿。异常后 reset() 清空位姿窗口和上次时间戳，防止跨异常累计稳定帧。即使异常前已有 4 帧，重置后也要重新积累 5 帧。当前配置要求窗口内任意两帧的位置差不超过 5 mm，朝向差不超过 3°。

### 第 3 课进度 · 从点云到纸箱候选区域

1. `publish()` 用 `reserve()` 预留容量，跳过包含 NaN 或无穷大的点，再把有效点从腕部相机坐标系转换到 `base_footprint`。预留容量不会增加元素个数。
2. 按货架层数调整 ROI。第二层的高度范围是 0.838～0.925 m。切换层数时清空滤波历史，避免混入上一层的目标。
3. [carton_geometry.cpp](../robot_client/ros2_ws/src/perception/robot_pose_estimation/src/carton_geometry.cpp) 先裁剪三维点，再投影到 XY 栅格。坐标减去 ROI 下界后除以 0.004 m，得到相对栅格位置。底盘 X 对应行，Y 对应列。上下堆叠的物体可能投影重合，所以先按高度筛选。
4. `cropped` 保留原始三维点，二维栅格用于分组。膨胀可以连接小间隙，减少一个纸箱被拆成多块的情况，也可能把相邻纸箱合并。
5. `connectedComponents()` 给连通区域编号，返回值包含背景 0。两个前景区域会分配三个分组。每个前景区域还需要经过几何拟合验证。

**第 3 课暂停点**　已理解三维点分组。pixel(p) 得到栅格位置，labels 查出区域编号，groups[id] 保存该区域的原始三维点。以后再深入 fit() 的尺寸检查和位姿计算。

## 第 4 课 · 一条抓取订单如何走完整个系统

以 RACK-B-L01-C02 为例，沿着订单看每个模块的输入、输出和职责。

| 环节 | 主要职责与交接 |
|---|---|
| RMS 前端与后台 | 前端通过 HTTP 提交机器人 ID、任务类型和货位。后台检查心跳、订单冲突和货位配置，查出停靠位姿并生成订单 ID。 |
| MQTT 与 robot_agent | 后台向 `rms/robot/<机器人ID>/order` 派发订单。车端校验 ID，将 JSON 转成 ROS 2 的 SubmitTask 请求，调用 /robot/tasks/submit。 |
| task_executor | 接单后协调导航、对接和抓取。显式记录阶段便于反馈进度、定位故障和处理取消。 |
| 导航与对接 | EKF 提供连续的局部运动估计，AMCL 结合地图与激光扫描纠偏。全局规划器给出路径，局部控制器生成速度指令。到站后利用 AprilTag 调整相对货架的位姿。 |
| 视觉与抓取 | 货架位置已知仍可能有纸箱摆放偏差。腕部深度相机定位纸箱，抓取模块安排预抓取和接近动作，MoveIt 管理规划与执行，ros2_control 驱动关节。 |
| 状态回传 | task_executor 发布 /robot/tasks/status，robot_agent 经 MQTT 上报，RMS 通过 WebSocket 更新看板。 |

### 工程复盘

- 已能解释通信和任务调度分开的好处。更换后台通信协议时，车端执行器仍可沿用 ROS 2 服务接口。
- AMCL 可使用轮式里程计提供的运动信息。EKF 有助于改善局部估计，AMCL 仍承担全局纠偏。
- 夹爪动作成功不能单独证明货物已抬起。可以结合夹持力、开合宽度和抬升后的视觉结果验证。
- 讨论过的恢复方案包括按失败阶段决定重试范围、限制重试次数、硬件故障上报。断网时需考虑本地安全能力和共享区域通行授权。
- 重连案例中，订单 001 已完成但结果丢失，机器人可能已经空闲。忙闲检查和接单 ACK 无法防止重复抓取。设计上应持久化订单与执行结果，按订单 ID 对账，重复请求返回历史结果。需进一步核对现有实现的去重范围、重启后能否恢复，以及结果未落盘时如何处理。

以上验证与恢复策略属于设计讨论，尚未逐项验证实现。

## 第 5 课 · 任务执行器与异步取消

[task_executor.cpp](../robot_client/ros2_ws/src/services/robot_task_executor/src/task_executor.cpp) 中，submit() 对已知任务 ID 返回已有状态，忙碌时拒绝其他新任务。Service 接单、Nav2 接受目标、导航成功是三个不同的结果。

导航回调按值捕获任务 ID，用 is_active(id) 避免旧响应影响新任务。导航成功后先检查取消请求，再按任务类型结束或进入对接。start_pick() 用 std::async 执行对接与抓取，让单线程 ROS 2 执行器继续处理请求。主线程每 100 ms 经 poll_pick() 检查进度和结果。

### 待办 · 独立重构练习（未开始）

- [ ] 学完 future、atomic、mutex、ROS 2 执行器和 Action 回调后，由我动手将对接与抓取从工作线程加定时轮询逐步改为事件驱动状态机。AI 负责指导和审查。当前保留原实现。
- [ ] 用阶段完成、失败和取消事件推进任务，保留任务 ID 校验、进度反馈和取消优先级。确认各阶段回调不会阻塞执行器。
- [ ] 对照验证单独导航、导航抓取、下游拒绝、中途取消和旧回调晚到。检查任务只结束一次，取消后不会误入下一阶段。

### 工作线程如何与主线程协作

- 取消请求通过共享的 `std::atomic_bool` 传递。主线程调用 `store(true)`，工作线程在检查点调用 `load()`。普通 bool 缺少同步保护时，并发读写可能产生数据竞争。分别调用原子 load 和 store 也不能保证整个判断与修改过程互斥。
- 工作线程写入进度、主线程取出进度时都锁住同一个 mutex。构造 lock_guard 时可能阻塞等待，离开大括号限定的作用域就自动解锁。
- 主线程用 `steps.swap(progress_->pending)` 交换两个 vector 的存储，避免在锁内逐个复制字符串。释放锁后再处理本地 steps，工作线程可以继续写入新进度。
- `valid()` 检查 future 是否关联共享状态。`wait_for(0秒)` 检查结果是否就绪。每 100 ms 检查一次，让单线程执行器有机会处理其他回调。循环忙等会占用 CPU，提前调用 get() 则可能阻塞。调用 get() 后该 future 失效。

**当前进度**　读到 [task_executor.cpp 第 304 行](../robot_client/ros2_ws/src/services/robot_task_executor/src/task_executor.cpp#L304) 的 `pick_future_.get()`。

**下一题**　如果 std::async 启动的抓取任务抛出 std::runtime_error，且任务内部未捕获，主线程调用 get() 时会发生什么？回答后继续看 poll_pick() 如何处理成功、取消、失败和异常。
