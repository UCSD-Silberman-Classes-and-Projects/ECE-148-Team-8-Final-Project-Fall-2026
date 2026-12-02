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

## Track: indoor roundabout

![Indoor roundabout track](docs/indoor_track.webp)

Because of rain the race moved indoors, to a roundabout taped on a wood floor: a ring between an inner and an outer **blue** line, split into two lanes by **white** dashes, with a straight road (yellow dashed centre line) joining it.

- **The car drives the outer lane, counterclockwise**, with the white dashes on its left. That matches how lane following works: it tracks one line and keeps it at `camera_centerline` (0.23, left of centre) in the image.
- Laps are short (roughly 10 s), so `min_lap_s` is now 3 s. Raise **Repeat window** or **Min marker size** in the GUI if a marker counts twice or from too far away.
- Place the five markers around the ring in order. Then use **Edit markers** in the GUI to put them in the same spots on the map.
- The GUI map is drawn from this photo (top-down, not to scale). The old outdoor track drawing is `docs/track_drawing.png`.

### Recalibrate lane following first

The lane calibration (`ucsd_robocar_lane_detection2_pkg/config/ros_racer_calibration.yaml` in the container, not in this repo) is set for **yellow** lines (hue 10–45, saturation ≥ 20). This track has no yellow on the ring, and the wood floor falls in that range: in the photo, **89 % of the bare floor passes the current filter**, so the car would not follow anything sensible.

Track the white dashes instead. They have low saturation and high brightness, which separates them from the wood (median HSV about 18 / 95 / 201) and from the blue tape. Starting values to tune from, with the car's camera on the track (class `calibration_node`):

| Parameter | Now (yellow) | Start here (white) |
|---|---|---|
| `Hue_low` / `Hue_high` | 10 / 45 | 0 / 179 |
| `Saturation_low` / `Saturation_high` | 20 / 255 | 0 / 45 |
| `Value_low` / `Value_high` | 60 / 255 | 190 / 255 |

Watch for glare: shiny spots on the floor can also look white. Raise `Value_low`, lower `Saturation_high` or use the `Width_min`/`Width_max` filter. If the car drives clockwise instead, the dashes are on its right, and `camera_centerline` would need to be about 0.77.

## Startup (quick checklist)

1. **Power on** the car (charged battery: the VESC cuts throttle below ~10.5 V) and turn on the laptop's Mobile Hotspot. Wait ~1 min for the Pi to join.
2. **Deploy the latest code** (only after changing anything in this repo). From the repo root in Git Bash on the laptop:
   ```bash
   bash scripts/deploy_to_car.sh      # copies the package into the container, builds it, runs the lap-logic tests
   ```
3. **Terminal 1** (camera + VESC):
   ```bash
   ssh robocar
   docker start Hriday                # only if it is stopped
   docker exec -it Hriday bash
   source_ros2
   ros2 launch ucsd_robocar_nav2_pkg all_nodes.launch.py
   ```
4. **Terminal 2** (lane following + checkpoints + lap timer + GUI):
   ```bash
   ssh robocar
   docker exec -it Hriday bash
   source_ros2
   ros2 launch race_checkpoints_pkg race.launch.py            # add laps:=1 for a quick test with the car in the air
   ```
5. **Open the GUI** on a laptop or phone on the hotspot: `http://ucsdrobocar-148-08.local:8080` (or `http://<car IP>:8080`).
6. Show the car the START marker (or drive past it) to release the throttle. It stops by itself after the last lap.

**Emergency stop:** Ctrl+C in Terminal 2 (stops lane following and the lap manager), then send zero throttle in case the VESC is still holding the last command, then Ctrl+C in Terminal 1:
```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

**Other launches (instead of step 4):**

| Launch | What it does | Motors |
|---|---|---|
| `identify.launch.py` | prints every marker the camera sees, plus the GUI | off |
| `demo.launch.py` | fake 3-lap race to try the GUI (lap 2 skips B) | off (output goes to `/demo/cmd_vel`) |

**GUI on the laptop, no car:** `python -I scripts/gui_test_server.py`, then open `http://localhost:8080`. Runs a simulated race with the real lap logic and layout code (Python standard library only, no ROS).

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
   - Quick test (car in the air): add `laps:=1`. Show Start (wheels spin), wait 3+ s, show Goal (wheels stop).

Each lap is Start → A → B → C → Goal, timed from Start to Goal. Between Goal and the next Start the car keeps driving. A lap is valid only if A, B and C were seen in order and it ended at Goal. If Goal is missed, the next Start closes that lap as invalid ("Goal missed").

Results are saved after every lap to `/home/projects/race_results/race_<timestamp>.json` and `.csv` inside the container. To copy them to the Pi: `docker cp Hriday:/home/projects/race_results ~/`.

### Tuning

Change these in the GUI's **Race settings** card (see below), or set the defaults in `config/race.yaml`.

| Parameter | GUI name | Default | Meaning |
|---|---|---|---|
| `laps_target` | Laps | 3 | circuits before auto-stop |
| `wait_for_start` | Wait for Start | true | zero throttle until the Start marker is seen |
| `min_lap_s` | Shortest lap | 3.0 | a Start or Goal sooner than this after a lap starts is ignored |
| `cooldown_s` | Repeat window | 3.0 | repeat sightings of a marker within this time count as one pass |
| `min_area_frac` | Min marker size | 0.002 (0.2 % of frame) | minimum marker size as a fraction of the image; raise it if markers trigger from too far away |
| `confirm_frames` | Frames to confirm | 2 | frames in a row a marker must be seen before it counts |

## Race settings from the GUI (applied live on the car)

The **Race settings** card in the GUI changes the settings above while everything is running. No restart or redeploy is needed.

- **Save & apply** saves the values on the car (`/home/projects/race_config/race_settings.json` in the container) and publishes them on `/race/settings`. `lap_manager_node` and `checkpoint_detector_node` switch to them immediately, even mid-race. The topic is latched, so nodes started later get the saved values too.
- Under each setting the card shows the value the car is **actually using right now** (✓ when it matches what you saved), or says the node isn't running.
- Lowering **Laps** to the number of laps already finished ends the race and stops the car right away. Raising it after the race has finished doesn't restart the car (relaunch for a new race).
- Turning **Wait for Start** off makes the car drive as soon as lane following runs.
- Settings never saved in the GUI keep their `race.yaml` value. **Reset to defaults** deletes the saved file and goes back to `race.yaml`.
- `race.launch.py laps:=N` sets the lap count for that run, even if another value was saved before. Saving Laps in the GUI during the run still changes it.

## Installing or updating on the car

From a laptop with `ssh robocar` set up, run `scripts/deploy_to_car.sh` in Git Bash. It copies the package into the container, builds it and runs the unit tests. Needed only when the code changes: settings and marker positions saved in the GUI are already on the car.

## Track layout (GUI only)

On the GUI's track map you can drag the markers to where they really are on the track and save. The layout is saved on the car at `/home/projects/race_config/track_layout.json` (inside the container; set by the `layout_file` parameter of `race_gui_node`). Editing is locked while a race is running.

The layout only changes **what the map shows**. It does not affect driving, marker detection or lap timing: the lap manager works purely from which marker the camera sees, in what order.

## Notes

- The container was created with `ROS_DOMAIN_ID=T08`, which is not a number. `~/.bashrc` overrides it to `8`, so interactive shells work. Scripts must `export ROS_DOMAIN_ID=8`.
- The OAK-D node publishes `camera/color/image_0` unless launched with `topic_name:=/camera/color/image_raw` (as `all_nodes` and `identify.launch.py` do).
