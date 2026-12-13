#!/bin/bash
set -eo pipefail
B=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)
unset WAYLAND_DISPLAY DISPLAY ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_AUTOMATIC_DISCOVERY_RANGE FASTDDS_DEFAULT_PROFILES_FILE FASTRTPS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI ROS_IP ROS_HOSTNAME ROS_MASTER_URI ROS_SECURITY_ENCLAVE_OVERRIDE AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
export PATH=/usr/local/bin:/usr/bin:/bin PYTHONDONTWRITEBYTECODE=1
source /home/lzz/.gemini/antigravity/scratch/tare_tunnel_top1_top2/tare_env.sh
scene=${R1_SCENE:-tunnel}
case "$scene" in tunnel|indoor) ;; *) exit 2;; esac
source /home/lzz/TARE_maps/setup.bash "$scene"
export PYTHONPATH="$B/../../repair-utils/evidence-deps:$PYTHONPATH"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=92 GAZEBO_IP=127.0.0.1 GAZEBO_MODEL_DATABASE_URI=""
export SENSOR_WORLD="${R1_INPUT:-$B/../../cmu_shift_p1/long}/sim/sensors.world"
