#!/usr/bin/env bash
# Perception only. No robot control or planner launch.
set -eo pipefail
cd "$(dirname "$0")/.."
backend=centerpose
camera=local
args=()
for arg in "$@"; do
    case "$arg" in
        pose_backend:=*) backend=${arg#*:=} ;;
        camera_source:=*) camera=${arg#*:=} ;;
        *) args+=("$arg") ;;
    esac
done
case "$camera" in
    local|robot) ;;
    *) echo 'Use camera_source:=local or camera_source:=robot' >&2; exit 2 ;;
esac
case "$backend" in
    centerpose)
        source /opt/ros/jazzy/setup.bash
        source /opt/ros_ws/install/setup.bash
        script=run_model.sh
        if [[ "$camera" == robot ]]; then script=run_robot.sh; fi
        exec "src/zedm_centerpose_eval/scripts/$script" "${args[@]}"
        ;;
    yopo)
        opts=(image_view:=false)
        if [[ -n "${DISPLAY:-}" ]]; then opts+=(task_ui:=true); fi
        if [[ "$camera" == robot ]]; then
            source ./zenoh_env.sh
            opts+=(use_camera:=false image_topic:=/zed/zed_node/left/image_rect_color
                   info_topic:=/zed/zed_node/left/camera_info)
        fi
        for arg in "${args[@]}"; do
            if [[ "$arg" != *:=* ]]; then
                echo 'YOPO takes all classes in one pass. Use only name:=value options.' >&2
                exit 2
            fi
        done
        exec src/ffw_yopo/scripts/live.sh "${opts[@]}" "${args[@]}"
        ;;
    *) echo 'Use pose_backend:=centerpose or pose_backend:=yopo' >&2; exit 2 ;;
esac
