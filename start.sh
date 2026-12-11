#!/bin/bash
# Usage: ./start.sh [map_name_or_path]
# Forklift is the only robot used.
# Examples:
#   ./start.sh                  (asks for a map; Enter = default map)
#   ./start.sh warehouse        (maps/warehouse.yaml)
#   ./start.sh /tmp/test.yaml   (full path)

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Adjust to wherever your maps live
MAP_DIR=~/mybot_ws/src/mybot/mybot_slam/maps

ROBOT=forklift

usage() {
    echo "Usage: $0 [map_name_or_path]"
    echo
    echo "Available maps in $MAP_DIR:"
    ls "$MAP_DIR"/*.yaml 2>/dev/null | xargs -n1 basename 2>/dev/null | sed 's/\.yaml$/  /' | sed 's/^/  - /'
}

# ---------- 1. Parse map (validated BEFORE killing anything) ----------
case "${1:-}" in
    -h|--help)
        usage
        exit 0
        ;;
esac

MAP_ARG="${1:-}"

# With no argument, offer a map choice
if [ -z "$MAP_ARG" ]; then
    echo "Available maps:"
    ls "$MAP_DIR"/*.yaml 2>/dev/null | xargs -n1 basename 2>/dev/null | sed 's/\.yaml$//' | sed 's/^/  - /'
    echo
    read -p "Map name (Enter for default): " MAP_ARG
fi

NAV_ARGS=""
MAP_FILE=""
if [ -n "$MAP_ARG" ]; then
    if [ -f "$MAP_ARG" ]; then
        MAP_FILE="$(realpath "$MAP_ARG")"            # full/relative path given
    else
        MAP_FILE="$MAP_DIR/${MAP_ARG%.yaml}.yaml"    # name given
    fi

    if [ ! -f "$MAP_FILE" ]; then
        echo "Map not found: $MAP_FILE"
        echo
        usage
        exit 1
    fi
    NAV_ARGS="map:=$MAP_FILE"
fi

# ---------- 2. Cleanup ----------
echo "Cleaning up previous ROS2/Gazebo processes..."

# Same cleanup list as mapping.sh.
"$SCRIPT_DIR/kill.sh"

sleep 2

source /opt/ros/humble/setup.bash
source ~/mybot_ws/install/setup.bash

# ---------- 3. Gazebo launch ----------
GAZEBO_LAUNCH="ros2 launch mybot_gazebo fork_gazebo.launch.py"

# ---------- 4. Log directory ----------
BASE_LOG_DIR=~/mybot_ws/src/mybot/logs
mkdir -p "$BASE_LOG_DIR"

i=1
while [ -d "$BASE_LOG_DIR/log$i" ]; do
    i=$((i+1))
done
RUN_DIR="$BASE_LOG_DIR/log$i"
mkdir -p "$RUN_DIR"

# Keep the existing combined launcher logs below, and also give ROS 2 a
# run-specific log directory.  This preserves one file per node (including
# Gazebo plugins, Nav2 servers, RViz, and controllers) instead of mixing every
# node's diagnostics only into gazebo.log or navigation.log.
ROS_RUN_LOG_DIR="$RUN_DIR/ros"
mkdir -p "$ROS_RUN_LOG_DIR"
GAZEBO_NODE_LOG_DIR="$RUN_DIR/gazebo"
NAVIGATION_NODE_LOG_DIR="$RUN_DIR/navigation"
mkdir -p "$GAZEBO_NODE_LOG_DIR" "$NAVIGATION_NODE_LOG_DIR"

# ---------- 5. Launch ----------
echo "Starting Gazebo ($ROBOT)..."
ROS_LOG_DIR="$ROS_RUN_LOG_DIR" $GAZEBO_LAUNCH \
    > >(tee "$RUN_DIR/gazebo.log" | python3 "$SCRIPT_DIR/split_node_logs.py" "$GAZEBO_NODE_LOG_DIR") \
    2>&1 &
GAZEBO_PID=$!

sleep 10

echo "Starting Navigation..."
ROS_LOG_DIR="$ROS_RUN_LOG_DIR" ros2 launch mybot_navigation navigation.launch.py $NAV_ARGS \
    > >(tee "$RUN_DIR/navigation.log" | python3 "$SCRIPT_DIR/split_node_logs.py" "$NAVIGATION_NODE_LOG_DIR") \
    2>&1 &
NAV_PID=$!

echo
echo "========================================="
echo "System Started Successfully ($ROBOT)"
echo "========================================="
echo "Map             : ${MAP_FILE:-default (from launch file)}"
echo "Gazebo PID      : $GAZEBO_PID"
echo "Navigation PID  : $NAV_PID"
echo "Logs saved in   : $RUN_DIR"
echo "Node logs       : $ROS_RUN_LOG_DIR"
echo "Gazebo nodes    : $GAZEBO_NODE_LOG_DIR"
echo "Nav2 nodes      : $NAVIGATION_NODE_LOG_DIR"
echo "========================================="