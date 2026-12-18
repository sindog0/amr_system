#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
repo_dir="$(cd -- "$script_dir/../../../../../.." && pwd -P)"
broker_port="${MQTT_BROKER_PORT:-18883}"
http_port="${RMS_PORT:-8080}"
map_yaml="${RMS_MAP_YAML:-$repo_dir/robot_client/ros2_ws/src/simulation/factory_world/maps/factory_map.yaml}"
rms_url="http://127.0.0.1:$http_port"

for command in node curl ss mosquitto_sub timeout; do
    if ! command -v "$command" >/dev/null; then
        echo "启动联调缺少命令 $command。" >&2
        exit 1
    fi
done

for port in "$broker_port" "$http_port"; do
    if [[ ! "$port" =~ ^[1-9][0-9]{0,4}$ ]] || (( port > 65535 )); then
        echo "端口无效：$port。" >&2
        exit 1
    fi
done

if ! [[ -r "$map_yaml" ]]; then
    echo "无法读取 RMS 地图：$map_yaml。" >&2
    exit 1
fi
if ! [[ -d "$repo_dir/rms_server/node_modules" ]]; then
    echo "请先安装 RMS 依赖：npm --prefix '$repo_dir/rms_server' ci" >&2
    exit 1
fi

port_in_use() {
    [[ -n "$(ss -Hltn "sport = :$1")" ]]
}

broker_ready() {
    timeout 2 mosquitto_sub -V mqttv5 -h 127.0.0.1 -p "$broker_port" \
        -t 'rms/robot/+/connection' -q 1 -E >/dev/null 2>&1
}

wait_ready() {
    local label="$1" pid="$2" probe="$3"
    local deadline=$((SECONDS + 15))
    until "$probe"; do
        if ! kill -0 "$pid" 2>/dev/null || (( SECONDS >= deadline )); then
            echo "$label 启动失败，请检查上方日志。" >&2
            return 1
        fi
        sleep 0.2
    done
    kill -0 "$pid" 2>/dev/null
}

rms_ready() {
    curl -fsS --max-time 2 "$rms_url/api/config" >/dev/null 2>&1
}

if port_in_use "$http_port"; then
    echo "RMS 端口 $http_port 已有进程监听。请先停止旧 RMS，或设置 RMS_PORT。" >&2
    exit 1
fi
if [[ "$http_port" == "$broker_port" ]]; then
    echo "RMS 与 MQTT Broker 需要不同的端口。" >&2
    exit 1
fi

children=()
cleanup() {
    local status=$? index pid
    trap '' INT TERM
    for ((index=${#children[@]} - 1; index >= 0; index--)); do
        pid="${children[index]}"
        kill -TERM "$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    done
    exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if broker_ready; then
    echo "复用 MQTT Broker 127.0.0.1:$broker_port"
else
    if port_in_use "$broker_port"; then
        echo "$broker_port 已被占用，且 MQTT 探测未通过。请检查该端口的服务。" >&2
        exit 1
    fi
    if ! command -v mosquitto >/dev/null; then
        echo "启动本机 Broker 需要安装 mosquitto。" >&2
        exit 1
    fi
    mosquitto -p "$broker_port" &
    children+=("$!")
    wait_ready "MQTT Broker" "$!" broker_ready
fi

RMS_MAP_YAML="$map_yaml" RMS_HOST=127.0.0.1 RMS_PORT="$http_port" \
    RMS_MQTT_URL="mqtt://127.0.0.1:$broker_port" node "$repo_dir/rms_server/api/server.mjs" &
children+=("$!")
wait_ready "RMS 后台" "$!" rms_ready
echo "RMS 看板 $rms_url"

SIM_WITH_ARM="${SIM_WITH_ARM:-gen3}" MQTT_BROKER_HOST=127.0.0.1 MQTT_BROKER_PORT="$broker_port" \
    PICK_MODE="${PICK_MODE:-vision}" \
    "$script_dir/start_simulation.sh" "$@" &
children+=("$!")

wait -n "${children[@]}"
