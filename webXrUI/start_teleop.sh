#!/bin/bash
# rosbridge（wss://:9090）と Web ページ（https://:8443）をまとめて起動する
cd "$(dirname "$0")"
trap 'kill 0' EXIT
if [ -z "$ROS_DISTRO" ]; then
  source /opt/ros/humble/setup.bash   # Jazzy なら humble を jazzy に変更
fi
ros2 launch rosbridge_server rosbridge_websocket_launch.xml \
  ssl:=true certfile:="$PWD/certs/cert.pem" keyfile:="$PWD/certs/key.pem" &
python3 https_server.py
