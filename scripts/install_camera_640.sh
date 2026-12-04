#!/bin/bash
# Camera at 640x400 instead of 1280x800 (same view, a quarter of the data). Our nodes all work at 640 wide
# anyway; on a USB 2 connection the full size only got 2-12 fps. Patches the class camera node in the
# container (original kept once as multi_cam_node.py.orig) and rebuilds the multi_cam package.
# Usage (Git Bash, from the repo root): bash scripts/install_camera_640.sh [ssh-host] [container]
# Undo: copy multi_cam_node.py.orig back over multi_cam_node.py and rebuild multi_cam (sensor2_ws).
# Takes effect the next time camera + VESC start (Stop everything, then Start car).
set -e
HOST=${1:-robocar}
CONTAINER=${2:-Hriday}
cd "$(dirname "$0")/.."
D=/home/projects/sensor2_ws/src/cameras/oakd/src/multi_cam_oak_lite/multi_cam
scp -q car_patches/multi_cam_node.py "$HOST":/tmp/multi_cam_node.py
ssh "$HOST" "bash -s" <<EOS
set -e
docker start $CONTAINER >/dev/null
docker exec $CONTAINER bash -c 'test -f $D/multi_cam_node.py.orig || cp -p $D/multi_cam_node.py $D/multi_cam_node.py.orig'
docker cp /tmp/multi_cam_node.py $CONTAINER:$D/multi_cam_node.py
rm -f /tmp/multi_cam_node.py
docker exec -i $CONTAINER bash -l <<'IN'
set -e
source /opt/ros/\$ROS_DISTRO/setup.bash
cd /home/projects/sensor2_ws && colcon build --packages-select multi_cam
IN
EOS
echo "Camera 640x400 installed on $HOST:$CONTAINER"
