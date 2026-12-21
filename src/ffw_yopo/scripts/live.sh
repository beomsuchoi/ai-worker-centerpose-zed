#!/usr/bin/env bash
# Foreground session using the settings tested with the laptop's ZED Mini.
set -eo pipefail
cd "$(dirname "$0")/../../.."
pidfile=$PWD/isaac_ros_assets/yopo/live.pid
pid=$(cat "$pidfile" 2>/dev/null || true)
if [[ "$pid" =~ ^[1-9][0-9]*$ ]] && ps -p "$pid" -o args= | grep -Fq 'ros2 launch ffw_yopo yopo.launch.py'; then
    if [[ ${1:-} == stop ]]; then
        kill -INT "$pid"
        for ((i=0; i<40; i++)); do
            if ! kill -0 "$pid" 2>/dev/null; then exit 0; fi
            sleep 0.25
        done
        echo 'The YOPO launch process is still shutting down.' >&2
        exit 1
    fi
    echo "YOPO already running as PID $pid. Use $0 stop to stop it." >&2
    exit 1
fi
if [[ ${1:-} == stop ]]; then
    echo 'No matching YOPO launch process.'
    exit 0
fi
echo $$ > "$pidfile"
exec src/ffw_yopo/scripts/run.sh depth_check:=true input_width:=416 cuda_graph:=true stabilize:=true "$@"
