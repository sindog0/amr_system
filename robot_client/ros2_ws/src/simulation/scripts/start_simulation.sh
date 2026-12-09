#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
workspace="$(cd -- "$script_dir/../../.." && pwd)"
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

nav_profile=()
amcl_profile=()
robot_package=wheeled_simulation
robot_launch=wheeled_simulation.launch.py
case "${SIM_WITH_ARM:-false}" in
    false) ;;
    true) robot_launch=wheeled_arm_simulation.launch.py ;;
    gen3)
        robot_package=wheeled_gen3_simulation
        robot_launch=wheeled_gen3_simulation.launch.py
        for description in "$robot_package" kortex_description robotiq_description; do
            if ! share="$(ros2 pkg prefix --share "$description" 2>/dev/null)"; then
                echo "Gen3 仿真缺少 $description，请按 wheeled_gen3_simulation/README.md 构建。" >&2
                exit 1
            fi
            export GZ_SIM_RESOURCE_PATH="$(dirname "$share")${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
        done
        profile_dir="$(ros2 pkg prefix --share "$robot_package")/config"
        if ! smac_share="$(ros2 pkg prefix --share nav2_smac_planner 2>/dev/null)"; then
            echo "Gen3 导航缺少 nav2_smac_planner。" >&2
            exit 1
        fi
        nav_profile=("profile_overrides:=$profile_dir/navigation_overrides.yaml"
                     "nav_to_pose_bt:=$profile_dir/navigate_with_corner_recovery.xml"
                     "lattice_filepath:=$smac_share/sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json")
        amcl_profile=("amcl_overrides:=$profile_dir/amcl_overrides.yaml" stationary_updates:=true "odom_topic:=$odom_topic")
        ;;
    *) echo "SIM_WITH_ARM 必须为 false、true 或 gen3。" >&2; exit 1 ;;
esac

start_launch factory_simulation factory_simulation.launch.py
wait_ready 'Gazebo 工厂世界' factory_ready

start_launch "$robot_package" "$robot_launch" world_name:=factory_map "$@" "use_ekf:=$use_ekf"
wait_ready '机器人控制器' robot_ready

exploration="${SIM_EXPLORE:-false}"
if [[ "$exploration" == true ]]; then
    start_launch wheeled_navigation exploration.launch.py \
        "save_path:=${SIM_EXPLORE_SAVE_PATH:-$PWD/explored_factory}"
else
    start_launch wheeled_navigation localization.launch.py "${amcl_profile[@]}"
fi
start_launch wheeled_navigation navigation.launch.py "odom_topic:=$odom_topic" "exploration:=$exploration" "${nav_profile[@]}"
if [[ "$robot_package" == wheeled_gen3_simulation && "$exploration" == false ]]; then
    start_launch wheeled_gen3_simulation rack_docking.launch.py
fi

if [[ -n "${MQTT_BROKER_HOST:-}" ]]; then
    accept_orders=true
    if [[ "$exploration" == true ]]; then accept_orders=false; fi
    start_launch robot_agent telemetry.launch.py \
        "broker_host:=$MQTT_BROKER_HOST" "broker_port:=${MQTT_BROKER_PORT:-1883}" \
        "robot_id:=${MQTT_ROBOT_ID:-factory-amr-01}" use_sim_time:=true "accept_orders:=$accept_orders"
fi

wait -n "${launch_pids[@]}"
