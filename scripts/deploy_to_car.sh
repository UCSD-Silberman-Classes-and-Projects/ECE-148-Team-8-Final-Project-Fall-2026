#!/bin/bash
# Copy race_checkpoints_pkg into the car's ROS 2 container and build it.
# Usage (Git Bash / Linux, from the repo root): scripts/deploy_to_car.sh [ssh-host] [container]
set -e
HOST=${1:-robocar}
CONTAINER=${2:-Hriday}
cd "$(dirname "$0")/.."
tar --exclude=__pycache__ -czf /tmp/race_pkg.tgz race_checkpoints_pkg
scp -q /tmp/race_pkg.tgz "$HOST":/tmp/race_pkg.tgz
rm -f /tmp/race_pkg.tgz
ssh "$HOST" "bash -s" <<EOF
set -e
docker start $CONTAINER >/dev/null
docker exec $CONTAINER rm -rf /home/projects/ros2_ws/src/race_checkpoints_pkg
docker cp /tmp/race_pkg.tgz $CONTAINER:/tmp/race_pkg.tgz
rm -f /tmp/race_pkg.tgz
docker exec -i $CONTAINER bash -l <<'IN'
set -e
cd /home/projects/ros2_ws/src && tar -xzf /tmp/race_pkg.tgz && rm -f /tmp/race_pkg.tgz
source /opt/ros/\$ROS_DISTRO/setup.bash
for f in \$(find /home/projects -name setup.bash -path "*install*" -not -path "*/ros2_ws/*"); do source "\$f"; done
cd /home/projects/ros2_ws && colcon build --symlink-install --packages-select race_checkpoints_pkg
python3 src/race_checkpoints_pkg/test/test_lap_logic.py && python3 src/race_checkpoints_pkg/test/test_race_settings.py && python3 src/race_checkpoints_pkg/test/test_track_calib.py && python3 src/race_checkpoints_pkg/test/test_lane_vision.py
IN
EOF
# the car control website (port 8000) runs the old code until restarted; its launches keep running
if ssh "$HOST" "docker exec $CONTAINER pgrep -f '[c]ar_control'" >/dev/null; then
  ssh "$HOST" "docker exec $CONTAINER pkill -TERM -f '[c]ar_control'"; sleep 2
  ssh "$HOST" "CONTAINER=$CONTAINER bash -s" < scripts/start_car_control.sh
fi
echo "Deployed to $HOST:$CONTAINER"
