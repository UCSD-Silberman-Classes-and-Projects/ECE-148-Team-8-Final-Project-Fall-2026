#!/bin/bash
# Make the car control website (http://<car>:8000) start by itself whenever the Pi boots.
# Run from a laptop in the repo root:  bash scripts/install_autostart.sh [ssh-host]
# Installs ~/start_car_control.sh on the Pi and one @reboot line in the user's crontab (no sudo).
# Undo: ssh robocar "crontab -l | grep -v start_car_control | crontab -"
set -e
HOST=${1:-robocar}
cd "$(dirname "$0")/.."
scp -q scripts/start_car_control.sh "$HOST":start_car_control.sh
ssh "$HOST" 'bash -s' <<'EOF2'
chmod +x ~/start_car_control.sh
LINE='@reboot for i in $(seq 1 30); do docker info >/dev/null 2>&1 && break; sleep 5; done; sleep 10; bash $HOME/start_car_control.sh > $HOME/car_control_boot.log 2>&1'
( crontab -l 2>/dev/null | grep -v start_car_control; echo "$LINE" ) | crontab -
echo "crontab now:"; crontab -l | grep start_car_control
EOF2
echo "Autostart installed on $HOST (takes effect at the next boot)"
