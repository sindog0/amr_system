#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
workspace="$(cd -- "$script_dir/../../../.." && pwd -P)"
ros_setup="/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"

if [[ ! -r "$ros_setup" || ! -r "$workspace/install/setup.bash" ]]; then
    echo "找不到 ROS 2 或工作空间的 setup.bash，请先安装 ROS 2 并构建工作空间。" >&2
    exit 1
fi
source "$ros_setup"
source "$workspace/install/setup.bash"

launch_pids=()
cleanup() {
    local status=$? pid
    trap '' INT TERM
    for pid in "${launch_pids[@]}"; do
        kill -INT -- "-$pid" 2>/dev/null || true
    done
    for ((attempt=0; attempt<40; attempt++)); do
        local running=0
        for pid in "${launch_pids[@]}"; do
            if kill -0 -- "-$pid" 2>/dev/null; then running=1; fi
        done
        if (( ! running )); then break; fi
        sleep 0.25
    done
    for pid in "${launch_pids[@]}"; do
        kill -KILL -- "-$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    done
    exit "$status"
}

check_launches() {
    local pid
    for pid in "${launch_pids[@]}"; do
        if ! kill -0 "$pid" 2>/dev/null; then
            echo "launch 进程 $pid 提前退出，请检查上方日志。" >&2
            exit 1
        fi
    done
}

start_launch() {
    # 单独建立进程组，退出时也能清理 launch 启动的子进程。
    setsid ros2 launch "$@" &
    launch_pids+=("$!")
}

wait_ready() {
    local description=$1
    shift
    local deadline=$((SECONDS + 120))
    while (( SECONDS < deadline )); do
        check_launches
        if "$@"; then return; fi
        sleep 1
    done
    echo "等待 ${description} 超时，请检查上方日志。" >&2
    exit 1
}

factory_ready() {
    timeout 5 gz service -l | grep -Fx '/world/factory_map/create' >/dev/null
}

robot_ready() {
    local controllers
    controllers="$(timeout 5 ros2 control list_controllers 2>/dev/null)" || return 1
    grep -Eq '^joint_state_broadcaster[[:space:]].*[[:space:]]active[[:space:]]*$' <<< "$controllers" &&
        grep -Eq '^diff_drive_controller[[:space:]].*[[:space:]]active[[:space:]]*$' <<< "$controllers"
}

pick_ready() {
    timeout 5 ros2 lifecycle get /bt_navigator | grep -Eq '^active[[:space:]]' &&
        timeout 5 ros2 action info /compute_path_to_pose | grep -Eq '^Action servers: [1-9]' &&
        timeout 5 ros2 action info /follow_path | grep -Eq '^Action servers: [1-9]' &&
        timeout 5 ros2 lifecycle get /docking_server | grep -Eq '^active[[:space:]]' &&
        timeout 5 ros2 action info /move_action | grep -Eq '^Action servers: [1-9]' &&
        timeout 5 ros2 action info /robot/manipulation/pick | grep -Eq '^Action servers: [1-9]' &&
        timeout 5 ros2 service list -t | grep -Fx '/robot/tasks/submit [robot_interfaces/srv/SubmitTask]' >/dev/null
}

if factory_ready || timeout 5 ros2 node list --no-daemon | grep -Fx '/controller_manager' >/dev/null; then
    echo "当前环境已有工厂世界或控制器，请先停止旧仿真实例。" >&2
    exit 1
fi

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

use_ekf="${SIM_USE_EKF:-true}"
case "$use_ekf" in
    true) odom_topic=/odometry/filtered ;;
    false) odom_topic=/sim/odom ;;
    *) echo "SIM_USE_EKF 必须为 true 或 false。" >&2; exit 1 ;;
esac

pick_mode="${PICK_MODE:-simulation}"
case "$pick_mode" in
    simulation) ;;
    vision|vision_fixed)
        if [[ "$use_ekf" != true || "${SIM_WITH_ARM:-false}" != gen3 ]]; then
            echo "视觉抓取需要 SIM_WITH_ARM=gen3 和 EKF。" >&2
            exit 1
        fi
        if [[ "$pick_mode" == vision_fixed ]]; then
            SIM_WITH_ARM=gen3_fixed
            pick_mode=vision
        fi ;;
    preview) SIM_WITH_ARM=gen3_preview ;;
    *) echo "PICK_MODE 必须为 simulation、preview、vision 或 vision_fixed。" >&2; exit 1 ;;
esac
nav_profile=()
amcl_profile=()
exploration="${SIM_EXPLORE:-false}"
start_pick_stack=false
robot_package=wheeled_gazebo
robot_launch=wheeled_gazebo.launch.py
case "${SIM_WITH_ARM:-false}" in
    false) ;;
    true) robot_launch=wheeled_arm_gazebo.launch.py ;;
    gen3|gen3_preview|gen3_fixed)
        robot_package=wheeled_gen3_gazebo
        robot_launch=wheeled_gen3_gazebo.launch.py
        for description in "$robot_package" kortex_description robotiq_description; do
            if ! share="$(ros2 pkg prefix --share "$description" 2>/dev/null)"; then
                echo "Gen3 仿真缺少 $description，请按 wheeled_gen3_gazebo/README.md 构建。" >&2
                exit 1
            fi
            export GZ_SIM_RESOURCE_PATH="$(dirname "$share")${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
        done
        if [[ "$SIM_WITH_ARM" != gen3 ]]; then
            if [[ -n "${MQTT_BROKER_HOST:-}" || "$exploration" == true ]]; then
                echo "定点测试请单独启动，不支持 RMS 或探索模式。" >&2
                exit 1
            fi
            set -- spawn_x:=-1.399 spawn_y:=4.60 spawn_yaw:=1.570796 camera_rtsp:=false "$@"
        fi
        nav_profile=(robot_model:=wheeled_gen3)
        amcl_profile=("${nav_profile[@]}" stationary_updates:=true "odom_topic:=$odom_topic")
        if [[ "$exploration" == false && "$SIM_WITH_ARM" != gen3_preview ]]; then
            start_pick_stack=true
            pick_package=robot_sim_evaluation
            if [[ "$pick_mode" == vision ]]; then pick_package=robot_manipulation; fi
            for package in wheeled_gen3_moveit_config robot_task_client robot_bringup "$pick_package" robot_task_executor robot_tag_detection robot_pose_estimation; do
                if ! ros2 pkg prefix "$package" >/dev/null 2>&1; then
                    echo "Gen3 抓取缺少 $package，请先构建该包。" >&2
                    exit 1
                fi
            done
            if timeout 5 ros2 node list --no-daemon | grep -Ex '/(move_group|task_executor|sim_pick_server|vision_pick_server)' >/dev/null; then
                echo "请先停止旧的 MoveIt 和任务执行器，Gen3 仿真会自动启动它们。" >&2
                exit 1
            fi
        fi
        ;;
    *) echo "SIM_WITH_ARM 必须为 false、true、gen3 或 gen3_preview。" >&2; exit 1 ;;
esac

start_launch factory_world factory_world.launch.py
wait_ready 'Gazebo 工厂世界' factory_ready

start_launch "$robot_package" "$robot_launch" world_name:=factory_map "$@" "use_ekf:=$use_ekf"
wait_ready '机器人控制器' robot_ready

if [[ "${SIM_WITH_ARM:-false}" == gen3_fixed ]]; then
    start_launch robot_bringup gen3_tasks.launch.py start_executor:=false pick_mode:=vision
    echo "定点抓取：ros2 action send_goal /robot/manipulation/pick robot_interfaces/action/PickAtDock '{object_id: rack_b_l01_c02}' --feedback"
    wait -n "${launch_pids[@]}"
    exit $?
fi

if [[ "${SIM_WITH_ARM:-false}" == gen3_preview ]]; then
    start_launch robot_bringup grasp_preview.launch.py start_detector:=true
    echo "仅预览，等待 RViz 显示抓取点后运行 ros2 service call /grasp_preview/plan std_srvs/srv/Trigger '{}'"
    wait -n "${launch_pids[@]}"
    exit $?
fi

if [[ "$exploration" == true ]]; then
    start_launch wheeled_navigation exploration.launch.py \
        "save_path:=${SIM_EXPLORE_SAVE_PATH:-$PWD/explored_factory}"
else
    start_launch wheeled_navigation localization.launch.py "${amcl_profile[@]}"
fi
start_launch wheeled_navigation navigation.launch.py "odom_topic:=$odom_topic" "exploration:=$exploration" "${nav_profile[@]}"
if [[ "$start_pick_stack" == true ]]; then
    start_executor=true
    if [[ -n "${MQTT_BROKER_HOST:-}" ]]; then start_executor=false; fi
    start_launch robot_bringup gen3_tasks.launch.py "start_executor:=$start_executor" "pick_mode:=$pick_mode"
fi

if [[ -n "${MQTT_BROKER_HOST:-}" ]]; then
    accept_orders=true
    if [[ "$exploration" == true ]]; then accept_orders=false; fi
    start_launch robot_agent telemetry.launch.py \
        "broker_host:=$MQTT_BROKER_HOST" "broker_port:=${MQTT_BROKER_PORT:-1883}" \
        "robot_id:=${MQTT_ROBOT_ID:-factory-amr-01}" use_sim_time:=true "accept_orders:=$accept_orders"
fi

if [[ "$start_pick_stack" == true ]]; then
    wait_ready 'Nav2、AprilTag 对接、MoveIt 和派单服务' pick_ready
    echo "Gen3 抓取已就绪：ros2 run robot_task_client dispatch_pick"
fi

wait -n "${launch_pids[@]}"
