#!/bin/bash
# Start the car control website (http://<car>:8000) inside the ROS container, if it is not running yet.
# Run on the Pi, or from a laptop:  ssh robocar 'bash -s' < scripts/start_car_control.sh
# Needed once after the car boots; after that, everything else is buttons in the browser.
CONTAINER=${CONTAINER:-Hriday}
docker start "$CONTAINER" >/dev/null || exit 1
if docker exec "$CONTAINER" pgrep -f "[c]ar_control" >/dev/null; then
  echo "Car control already running"
else
  docker exec -d "$CONTAINER" bash -c 'export ROS_DOMAIN_ID=8; source /opt/ros/$ROS_DISTRO/setup.bash;
    for f in $(find /home/projects -name setup.bash -path "*install*" -not -path "*/ros2_ws/*"); do source "$f"; done;
    source /home/projects/ros2_ws/install/setup.bash;
    exec ros2 run race_checkpoints_pkg car_control > /home/projects/car_control.log 2>&1'
  sleep 4
  docker exec "$CONTAINER" pgrep -f "[c]ar_control" >/dev/null && echo "Car control started" || { echo "Car control did not start:"; docker exec "$CONTAINER" tail -5 /home/projects/car_control.log; exit 1; }
fi
echo "Open http://$(hostname).local:8000  (or http://$(hostname -I | awk '{print $1}'):8000)"
