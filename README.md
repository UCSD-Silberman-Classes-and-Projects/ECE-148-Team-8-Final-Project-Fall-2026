# ECE/MAE 148 Team 8 Final Project: Checkpoint Lap Timer

The car uses its existing ROS 2 lane following to drive a course, while an ArUco-based system
checks the checkpoint order and records lap times.

## Must-haves

- Recognizes the Start and Goal markers and checkpoints A, B and C (ArUco markers).
- Holds the car still until the Start marker is seen.
- Checks the order Start → A → B → C → Goal. Repeat sightings are not counted twice, and missing or out-of-order checkpoints are flagged.
- Records lap times, the time at each checkpoint, the lap count, and whether each lap was valid.
- Stops the car automatically after 3 completed circuits and saves the results as JSON and CSV.

## Markers

ArUco dictionary `DICT_4X4_50`. Printable PNGs are in [`markers/`](markers/) (print them at least 15 cm wide).

| ID | Label  |
|----|--------|
| 0  | START  |
| 1  | A      |
| 2  | B      |
| 3  | C      |
| 4  | GOAL   |

The mapping is set in `race_checkpoints_pkg/config/race.yaml` (`marker_ids` / `marker_labels`).

## How it fits together

```
OAK-D ──/camera/color/image_raw──┬─> lane_detection_node ─/centroid─> lane_guidance_node ─/cmd_vel_lane─┐
                                 │                                                                       v
                                 └─> checkpoint_detector_node ─/race/checkpoint─> lap_manager_node ─/cmd_vel─> VESC
                                         │                                              │
                                         └── /race/debug_image (camera + overlay) <── /race/status (JSON)
```

- **`checkpoint_detector_node`**: finds markers. A marker must be in view for 2 frames in a row, and close enough (`min_area_frac`), before it counts. It then publishes the label once per pass.
- **`lap_manager_node`** (logic in `lap_logic.py`, tested in `test/`): checks the checkpoint order and times the laps. It passes the lane-following commands through to the motors and holds zero throttle once the race is finished.
- **`aruco_identify_node`**: test tool. It prints every marker the camera sees, with its ID and ArUco dictionary.

## Running on the car

Everything runs inside the ROS 2 container `Hriday` on the Pi (ROS 2 Jazzy, `ROS_DOMAIN_ID=8`).

```bash
ssh robocar                        # or a VS Code Remote-SSH terminal on the car
docker start Hriday                # only if it is stopped
docker exec -it Hriday bash
source_ros2
```

### Step 1: identify markers (camera only, motors off)

```bash
ros2 launch race_checkpoints_pkg identify.launch.py
```

Hold markers up to the camera. Each one prints a line like:

```
>>> A
```

Every 5 s it also prints `(camera OK, N frames checked)`. Stop it with Ctrl+C.

### Full race

1. Set `camera_nav: 0` in `ucsd_robocar_nav2_pkg/config/node_config.yaml`, because the race launch starts lane following itself.
2. Terminal 1: `ros2 launch ucsd_robocar_nav2_pkg all_nodes.launch.py` (starts the camera and VESC).
3. Terminal 2: `source_ros2 && ros2 launch race_checkpoints_pkg race.launch.py`.
   - Quick test (car in the air): add `laps:=1`. Show Start (wheels spin), wait 8+ s, show Goal (wheels stop).

Each lap is Start → A → B → C → Goal, timed from Start to Goal. Between Goal and the next Start the car keeps driving. A lap is valid only if A, B and C were seen in order and it ended at Goal. If Goal is missed, the next Start closes that lap as invalid ("Goal missed").

Results are saved after every lap to `/home/projects/race_results/race_<timestamp>.json` and `.csv` inside the container. To copy them to the Pi: `docker cp Hriday:/home/projects/race_results ~/`.

### Tuning (`config/race.yaml`)

| Parameter | Default | Meaning |
|---|---|---|
| `laps_target` | 3 | circuits before auto-stop |
| `min_area_frac` | 0.002 | minimum marker size as a fraction of the image; raise it if markers trigger from too far away |
| `cooldown_s` | 3.0 | repeat sightings of a marker within this time count as one pass |
| `min_lap_s` | 8.0 | a Start or Goal sooner than this after a lap starts is ignored |
| `wait_for_start` | true | zero throttle until the Start marker is seen |

## Installing or updating on the car

From a laptop with `ssh robocar` set up, run `scripts/deploy_to_car.sh` in Git Bash. It copies the package into the container and builds it.

## Notes

- The container was created with `ROS_DOMAIN_ID=T08`, which is not a number. `~/.bashrc` overrides it to `8`, so interactive shells work. Scripts must `export ROS_DOMAIN_ID=8`.
- The OAK-D node publishes `camera/color/image_0` unless launched with `topic_name:=/camera/color/image_raw` (as `all_nodes` and `identify.launch.py` do).
