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

- **`checkpoint_detector_node`**: finds markers. A marker counts once it is close enough (`min_area_frac`, 0.7 % of the frame) in `confirm_frames` frames in a row (1). It then publishes the label once per pass. While the race waits for START and START is in view, it re-sends START every second (so a START seen before the lap manager was listening still starts the race). Every sighting is also written to a trace (`/home/projects/marker_trace/trace_<time>.csv`: time, id, size, position, counted) for tuning the marker size.
- **`lap_manager_node`** (logic in `lap_logic.py`, tested in `test/`): checks the checkpoint order and times the laps. It passes the lane-following commands through to the motors and holds zero throttle once the race is finished.
- **`aruco_identify_node`**: test tool. It prints every marker the camera sees, with its ID and ArUco dictionary.

## Track: indoor roundabout

![Indoor roundabout track](docs/indoor_track.webp)

The track is a roundabout taped on a wood floor: a ring between an inner and an outer **blue** line, split into two lanes by **white** dashes, with **two entry roads** (yellow dashed centre lines) joining it.

- **The car drives the outer lane, counterclockwise**, with the white dashes on its left and the blue outer edge on its right. It only drives the circle, never the entry roads.
- Laps are short (roughly 10 s), so `min_lap_s` is now 3 s. Raise **Repeat window** or **Min marker size** in the GUI if a marker counts twice or from too far away; lower Min marker size if one is missed (0.7 % caught every marker on every circle on Dec 3).
- Place the five markers around the ring in order. Then use **Edit markers** in the GUI to put them in the same spots on the map.
- The GUI map shows it top-down like a street map (not to scale): white lines on the ring (solid edge, dashed lane divider), yellow centre lines and white yield lines on the two entries.

### Circle following (blue edge)

The car only drives the circle: it must never turn off into the two straight entry roads. The white dashes were too sparse to steer from (no line in about half the frames), so this package has its own `lane_detection_node` (used by `race.launch.py` by default) that follows the **continuous blue outer edge tape**, kept at 80 % from the left (the car is in the outer lane, counterclockwise, with the edge on its right):

- **Fixed ring turn:** the car always steers the ring's left turn (*Ring turn*, steering error −0.5). The blue edge only fine-tunes it: at most 0.4 more left (*Line may add left*) and at most 0.25 less left (*Line may ease the turn by*). Just before each entry the edge bends outward along the entry road, and the straights have blue edges too; without these limits the car follows them off the ring.
- **Entry gaps:** where the edge is missing (each entry), the car steers a firmer left (*Turn with no line*, −1.0) until it sees the edge again.
- **Ignored:** blue left of 35 % (the island line), white and yellow tape, and dark blue (jeans: same hue as the tape but brightness below 50; the tape is 140–220).
- It publishes `/centroid` with the class node's meaning, and the class `lane_guidance_node` steers from it, with the PID slightly changed for the ring in `race.yaml` (`lane_guidance_node`: Kp 0.60, Kd 0.15; class 0.52 / 0.21).
- **Tune it live in the GUI** under Race settings → *Circle following*. Switch the camera card to **Lane view** to see it: magenta = blue tape, green = where the edge should be, red = the edge being followed, `LIMITED` = the edge wanted more than the limits allow.
- **Record Lane view** saves that view twice a second on the car (`/home/projects/lane_frames/<time>/`) to look at a run afterwards.
- Keep people out of the camera's view during a run (legs and bags in front of the car were the biggest problem in early tests).

Tuned on Dec 2 (works, including the entries):

| GUI name | Value | Change it when |
|---|---|---|
| Ring turn | −0.5 | circle too big: more negative; too tight: less negative |
| Turn with no line | −1.0 | goes straight out at an entry: more negative; cuts into the island there: less negative (−0.7 was worse than −0.9, −1.0 better). With Kp 0.60, −1.0 is 60 % of full steering |
| Line may ease the turn by | 0.25 | struggles to correct after an entry: raise (0.15 was too little); heads down a straight: lower |
| Line may add left | 0.4 | drifts outward on the ring: raise |
| Blue edge position | 80 % | too close to the edge: raise; too far in: lower |

Tune with the car on the track and **motors off**: `identify.launch.py` runs the camera, marker check, Lane view and GUI, without steering or the VESC.

### Using only Start and Goal

Turn off *Use checkpoint A/B/C* (Race settings → Lap timer). A lap is then START → GOAL and still counts as valid; the map hides the unused markers.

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
| `identify.launch.py` | prints every marker the camera sees, lane detection (Lane view), GUI | off |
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

Each lap is Start → A → B → C → Goal, timed from Start to Goal. Between Goal and the next Start the car keeps driving.

- **Strict order (default, GUI: Strict order):** only the next marker counts. Any other sighting is ignored (logged as `ignored: still waiting for A`), and START / GOAL don't end the lap early: the car keeps circling until it sees the marker it needs. Every finished lap is valid; the lap time includes the extra circles (`extra_circles` in the results). If a marker can never be seen, the car circles until stopped. Tested Dec 3 by taking A, then B, C and GOAL off the track: nothing out of order ever counted.
- **Strict order off:** markers count in any order; a lap is valid only if A, B and C were seen in order and it ended at Goal. If Goal is missed, the next Start closes that lap as invalid ("Goal missed").

Results are saved after every lap to `/home/projects/race_results/race_<timestamp>.json` and `.csv` inside the container. To copy them to the Pi: `docker cp Hriday:/home/projects/race_results ~/`.

### Tuning

Change these in the GUI's **Race settings** card (see below), or set the defaults in `config/race.yaml`.

| Parameter | GUI name | Default | Meaning |
|---|---|---|---|
| `laps_target` | Laps | 3 | circuits before auto-stop |
| `wait_for_start` | Wait for Start | true | zero throttle until the Start marker is seen |
| `min_lap_s` | Shortest lap | 3.0 | a Start or Goal sooner than this after a lap starts is ignored |
| `cooldown_s` | Repeat window | 3.0 | repeat sightings of a marker within this time count as one pass |
| `min_area_frac` | Min marker size | 0.007 (0.7 % of frame) | minimum marker size as a fraction of the image; raise it if markers trigger from too far away, lower it if one is missed |
| `confirm_frames` | Frames to confirm | 1 | frames in a row a marker must be seen before it counts (the camera gives ~6 fps, so a passing marker is often in view for 1-2 frames) |
| `strict_order` | Strict order | true | only the next marker counts; others are ignored and the car keeps circling |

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

### Marker calibration (learned from driving)

Instead of placing the markers by hand, the car can learn where they are. On the ring the car drives at a steady speed, so position is time (`track_calib.py`, used by `race_gui_node`):

1. **One circle** = START seen to START seen again. The first circle after a standing start (slow while the car speeds up) and circles that take more than 1.5x the usual time (car stopped, START missed) are skipped. Every marker the detector confirms in between sits `time since START ÷ circle time` of the way round (counterclockwise from START). Each circle adds a sample; positions are averaged (circular mean) over the last 12 circles. Circles that are too long (car stopped, START missed) are ignored.
2. While driving, the map shows **dashed circles** where the car saw each marker, and the **Marker calibration** panel lists them (percent round from Start, how often seen, spread, and whether the map agrees).
3. **Auto-place:** after every learned circle the map's markers move to the learned spots by themselves (also during a race; `auto_place` parameter of `race_gui_node`, default on). **Use learned positions** does the same by hand. START stays where it is on the map: put it in its real spot once (it's at the top right of the ring, next to the entry). Markers never seen keep their spot if it still fits the lap order, otherwise they're spread evenly between their neighbours. **Clear** forgets everything and starts again.
4. **Live car position:** once a circle has been timed, the car on the map is placed from the last marker it passed plus the time since then. Every marker it passes corrects it, and it disappears if no marker comes for 1.25 circles (car stopped or markers missed). Before the first timed circle the old between-markers estimate is used.

What was learned is kept on the car in `/home/projects/race_config/ring_calib.json` (`calib_file` parameter), so it survives a restart. Try it on a laptop with markers that are "really" elsewhere: `python -I scripts/gui_test_server.py --calib-demo`.

## Notes

- The container was created with `ROS_DOMAIN_ID=T08`, which is not a number. `~/.bashrc` overrides it to `8`, so interactive shells work. Scripts must `export ROS_DOMAIN_ID=8`.
- The OAK-D node publishes `camera/color/image_0` unless launched with `topic_name:=/camera/color/image_raw` (as `all_nodes` and `identify.launch.py` do).
