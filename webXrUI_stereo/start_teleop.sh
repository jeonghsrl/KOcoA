#!/bin/bash
# rosbridge（wss://:9090）と Web ページ（https://:8443）をまとめて起動する
# 引数はそのまま https_server.py に渡す
#   例) ./start_teleop.sh --cam 0 --width 2560 --height 720   … 左右並びの1台
#   例) ./start_teleop.sh --cam 0 --cam2 2                    … 左右が別デバイス
cd "$(dirname "$0")"
trap 'kill 0' EXIT
if [ -z "$ROS_DISTRO" ]; then
  source /opt/ros/humble/setup.bash   # Jazzy なら humble を jazzy に変更
fi
ros2 launch rosbridge_server rosbridge_websocket_launch.xml \
  ssl:=true certfile:="$PWD/certs/cert.pem" keyfile:="$PWD/certs/key.pem" &
python3 https_server.py "$@"
