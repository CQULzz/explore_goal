#!/bin/bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
out="$(realpath -m "$2")"
mkdir -p "$out"
scratch=$(mktemp -d "$out/.trial_XXXXXXXX")
export HOME="$scratch" XDG_CACHE_HOME="$scratch/cache" ROS_HOME="$scratch/ros" ROS_LOG_DIR="$scratch/ros/log" GAZEBO_LOG_PATH="$scratch/gz" TMPDIR="$scratch/tmp"
mkdir -p "$ROS_LOG_DIR" "$GAZEBO_LOG_PATH" "$TMPDIR"
port=$(/usr/bin/python3 -B -c "import socket;s=socket.socket();s.bind(('127.0.0.1',0));print(s.getsockname()[1]);s.close()")
export GAZEBO_MASTER_URI="http://127.0.0.1:$port"
exec /usr/bin/python3 -u -B "$B/sample.py" "$@"
