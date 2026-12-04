#!/bin/bash
# Install our patched class VESC node (car_patches/vesc_twist_node.py: battery voltage for the car page)
# into the car's container and rebuild that package. The original is kept once as vesc_twist_node.py.orig.
# Usage (Git Bash, from the repo root): bash scripts/install_vesc_battery.sh [ssh-host] [container]
# Undo: copy vesc_twist_node.py.orig back over vesc_twist_node.py and rebuild ucsd_robocar_actuator2_pkg.
# Takes effect the next time camera + VESC start (Stop everything, then Start car).
set -e
HOST=${1:-robocar}
CONTAINER=${2:-Hriday}
cd "$(dirname "$0")/.."
D=/home/projects/ros2_ws/src/ucsd_robocar_hub2/ucsd_robocar_actuator2_pkg/ucsd_robocar_actuator2_pkg
scp -q car_patches/vesc_twist_node.py "$HOST":/tmp/vesc_twist_node.py
ssh "$HOST" "bash -s" <<EOF
set -e
docker start $CONTAINER >/dev/null
docker exec $CONTAINER bash -c 'test -f $D/vesc_twist_node.py.orig || cp -p $D/vesc_twist_node.py $D/vesc_twist_node.py.orig'
docker cp /tmp/vesc_twist_node.py $CONTAINER:$D/vesc_twist_node.py
rm -f /tmp/vesc_twist_node.py
docker exec -i $CONTAINER bash -l <<'IN'
set -e
source /opt/ros/\$ROS_DISTRO/setup.bash
cd /home/projects/ros2_ws && colcon build --packages-select ucsd_robocar_actuator2_pkg
IN
EOF
echo "VESC battery reading installed on $HOST:$CONTAINER"
