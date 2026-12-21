#!/usr/bin/env bash
# Perception only. No robot control or planner launch.
set -eo pipefail
cd "$(dirname "$0")/.."
backend=centerpose
camera=
args=()
for arg in "$@"; do
    case "$arg" in
        pose_backend:=*) backend=${arg#*:=} ;;
        camera_source:=local|camera_source:=robot) camera=${arg#*:=} ;;
        camera_source:=*) echo 'Use camera_source:=local or camera_source:=robot' >&2; exit 2 ;;
        *) args+=("$arg") ;;
    esac
done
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
        # AI Worker bringup owns the ZED unless a local camera is requested.
        use_camera=
        extra=()
        for arg in "${args[@]}"; do
            case "${arg,,}" in
                use_camera:=true|use_camera:=1) use_camera=true ;;
                use_camera:=false|use_camera:=0) use_camera=false ;;
                use_camera:=*) echo 'Use use_camera:=true or use_camera:=false' >&2; exit 2 ;;
                *:=*) extra+=("$arg") ;;
                *) echo 'YOPO takes all classes in one pass. Use only name:=value options.' >&2; exit 2 ;;
            esac
        done
        if [[ "$use_camera" == true ]]; then
            if [[ "$camera" == robot ]]; then
                echo 'camera_source:=robot cannot start a local ZED. Use camera_source:=local.' >&2
                exit 2
            fi
            camera=local
        fi
        if [[ "$camera" == local ]]; then
            opts+=(use_camera:="${use_camera:-true}")
        else
            source ./zenoh_env.sh
            opts+=(use_camera:=false image_topic:=/zed/zed_node/left/image_rect_color
                   info_topic:=/zed/zed_node/left/camera_info)
        fi
        exec src/ffw_yopo/scripts/live.sh "${opts[@]}" "${extra[@]}"
        ;;
    *) echo 'Use pose_backend:=centerpose or pose_backend:=yopo' >&2; exit 2 ;;
esac
