#!/bin/bash
# run_calib_interactive.sh - launch the interactive LiDAR-camera calibration tool.
#
# Offline (recommended, no ROS needed):
#   ./run_calib_interactive.sh
#       reads <repo>/frame/image.jpg + cloud.npy
#   ./run_calib_interactive.sh --frame <dir>
#       reads <dir>/image.jpg + cloud.npy
#
# Online (ROS 1):
#   ./run_calib_interactive.sh --online --image-topic /usb_cam0/image_raw \
#       --point-topic /point_cloud_raw
#       (play a bag first, e.g. rosbag play --loop your.bag)
#
# Keys: A/D=X  Q/E=Y  W/S=Z  Left/Right=yaw  Up/Down=pitch  Z/C=roll
#       1-5=distortion coeff  [/]=adjust  0=reset  P=point size  +/-=step
#       R=reset  Esc=quit (prints manual_T)
#
# Set PYTHON=/usr/bin/python3 if your default python3 is a conda env without
# OpenCV or without the ROS Python packages.
set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

PY="${PYTHON:-}"
if [ -z "$PY" ]; then
    if [ -x /usr/bin/python3 ]; then
        PY=/usr/bin/python3
    else
        PY=python3
    fi
fi

if [ "${1:-}" = "--online" ]; then
    shift
    if [ -f /opt/ros/noetic/setup.bash ]; then
        # shellcheck disable=SC1091
        source /opt/ros/noetic/setup.bash
    fi
    exec "$PY" "$DIR/interactive_calib.py" "$@"
else
    FRAME_DIR="$DIR/frame"
    if [ "${1:-}" = "--frame" ]; then
        if [ -z "${2:-}" ]; then
            echo "usage: $0 --frame <dir>" >&2
            exit 1
        fi
        FRAME_DIR="$2"
        shift 2
    fi
    exec "$PY" "$DIR/interactive_calib.py" --offline-dir "$FRAME_DIR" "$@"
fi
