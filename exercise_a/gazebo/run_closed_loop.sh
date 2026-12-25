#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
mkdir -p build
cmake -S ../../ros2_ws/src/uuv_control -B build/ros_node -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
cmake --build build/ros_node --target stabilization_node ClosedLoopPlant --parallel 3
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/build/ros_node:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_PARTITION="uuv_closed_loop_$$"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-86}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
children=()
cleanup() {
  if (( ${#children[@]} )); then
    kill -INT "${children[@]}" 2>/dev/null || true
    wait "${children[@]}" 2>/dev/null || true
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge \
  '/uuv/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
  '/uuv/actuator_commands@actuator_msgs/msg/Actuators]gz.msgs.Actuators' \
  '/uuv/failed_thruster@std_msgs/msg/Int32[gz.msgs.Int32' \
  '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' >build/closed_bridge.log 2>&1 &
children+=("$!")
build/ros_node/stabilization_node --ros-args -r __ns:=/uuv \
  -p use_sim_time:=true -p thruster_limit:=2.0 \
  -p target_surge:="${UUV_TARGET_SURGE:-0.0}" \
  -p target_sway:="${UUV_TARGET_SWAY:-0.0}" >build/closed_node.log 2>&1 &
children+=("$!")
gz sim -r "$@" "$PWD/../../ros2_ws/src/uuv_control/worlds/closed_loop.sdf" &
children+=("$!")
wait -n "${children[@]}"
