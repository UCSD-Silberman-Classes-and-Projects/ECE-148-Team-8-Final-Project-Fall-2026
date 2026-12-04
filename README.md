# ECE/MAE 148 Team 8 Final Project (Fall 2026): Roundabout Racer with Checkpoint Lap Timer

The car drives laps around an indoor roundabout with **its own circle-following vision** (it follows
the blue outer edge of the ring), while an ArUco marker system checks the checkpoint order and times
each lap. Everything is started, watched and tuned from **one web page** on the car, no terminal needed.

## Must-haves

- Recognizes the Start and Goal markers and checkpoints A, B and C (ArUco markers).
- Holds the car still until the Start marker is seen.
- Checks the order Start → A → B → C → Goal. Repeat sightings are not counted twice, and missing or out-of-order checkpoints are flagged.
- Records lap times, the time at each checkpoint, the lap count, and whether each lap was valid.
- Stops the car automatically after the set number of circuits and saves the results as JSON and CSV.

## Hardware

| Part | What |
|---|---|
| Computer | Raspberry Pi 5, ROS 2 Jazzy in Docker (class image `ucsd_robocar:stable`) |
| Camera | Luxonis OAK-D Lite, colour sensor only, 640x400 |
| Motor control | VESC (drive motor + steering servo) |
| Battery | 4S LiPo (14.8-16.8 V) |
| Markers | 5 printed ArUco markers, `DICT_4X4_50`, ids 0-4 |
| Track | indoor roundabout, blue tape on a wood floor |

## What is ours and what comes from the class

The class stack (`ucsd_robocar_nav2_pkg`, `ucsd_robocar_lane_detection2_pkg`) gives us the camera, the VESC and the steering controller. Everything else is in this package (`race_checkpoints_pkg`):

| Part | Where it comes from |
|---|---|
| Camera (OAK-D Lite) + VESC (`all_nodes.launch.py`) | class, with two small patches in `car_patches/` (640x400 frames, battery voltage) |
| **Lane detection:** finding the line to follow | **ours** (`lane_detection_node`, `lane_vision.py`): blue-edge circle following. The class `lane_detection_node` (white/yellow line centroid) is **not used** any more; it could not keep the car on the ring and off the entry roads |
| Steering from `/centroid` (PID) and throttle | class `lane_guidance_node`, with our PID values for the ring (`race.yaml`: Kp 0.60, Kd 0.15; class 0.52 / 0.21) |
| Markers, lap timer, holding/stopping the car | ours (`checkpoint_detector_node`, `lap_manager_node`, `lap_logic.py`) |
| Web page: map, laps, camera, settings, start/stop | ours (`race_gui_node`, `car_control.py`, `web/`) |

## Markers

ArUco dictionary `DICT_4X4_50`. Printable PNGs are in [`markers/`](markers/) (print them at least 15 cm wide).

| ID | Label  |
|----|--------|
| 0  | START  |
| 1  | A      |
| 2  | B      |
| 3  | C      |
| 4  | GOAL (shown as "Finish" in the testing document) |

The mapping is set in `race_checkpoints_pkg/config/race.yaml` (`marker_ids` / `marker_labels`).

## How it fits together

```
OAK-D ──/camera/color/image_raw──┬─> lane_detection_node (ours) ─/centroid─> lane_guidance_node (class) ─/cmd_vel_lane─┐
                                 │                                                                                    v
                                 └─> checkpoint_detector_node ─/race/checkpoint─> lap_manager_node ──────────/cmd_vel─> VESC
                                                                                       │
              browser ──:8000──> car_control.py ──:8080──> race_gui_node <──/race/status, /race/settings (live)──┘
```

- **`lane_detection_node`** (logic in `lane_vision.py`): circle following, see below. Publishes the steering error on `/centroid` with the class node's meaning, so the class `lane_guidance_node` steers from it unchanged, and a **Lane view** picture of what it sees.
- **`checkpoint_detector_node`**: finds markers. A marker counts once it is close enough (`min_area_frac`, 0.7 % of the frame) in `confirm_frames` frames in a row (1), then the label is published once per pass. While the race waits for START with START in view, it re-sends START every second (so a START seen before the lap manager was listening still starts the race). Every sighting is written to a trace (`/home/projects/marker_trace/trace_<time>.csv`: time, id, size, position, counted) for tuning the marker size.
- **`lap_manager_node`** (logic in `lap_logic.py`, tested in `test/`): checks the checkpoint order and times the laps. It passes the steering/throttle from lane following through to the VESC, holds zero throttle until START, with *Motors off*, and after the last lap.
- **`race_gui_node`**: the race monitor web page and its API on port 8080 (only while the race runs).
- **`car_control.py`**: the always-on web server on port 8000. It starts and stops the launches and serves the same page, passing everything else to `race_gui_node`.
- **`aruco_identify_node`**: test tool that prints every marker the camera sees, with its ID and ArUco dictionary.

## Track: indoor roundabout

![Indoor roundabout track](docs/indoor_track.webp)

A roundabout taped on a wood floor: a ring between an inner and an outer **blue** line, split into two lanes by **white** dashes, with **two entry roads** (yellow dashed centre lines) joining it.

- **The car drives the outer lane, counterclockwise**, with the white dashes on its left and the blue outer edge on its right. It only drives the circle, never the entry roads.
- **START is at the top right of the ring**, next to the first entry, so the first entry comes right after the start. Make sure START is **not** in the camera's view when the race starts unless you want it to go at once.
- A circle takes about 15 s, so the shortest lap (`min_lap_s`) is 3 s.
- The page's map shows the track top-down like a street map (not to scale).

## Circle following (blue edge)

The white dashes were too sparse to steer from (no line in about half the frames) and the class line finder kept taking the car down the entry roads, so `lane_detection_node` follows the **continuous blue outer edge tape** instead, kept at 80 % from the left of the image:

- **Fixed ring turn:** the car always steers the ring's left turn (*Ring turn*, steering error −0.5). The blue edge only fine-tunes it: at most 0.4 more left (*Line may add left*) and at most 0.25 less left (*Line may ease the turn by*). Just before each entry the edge bends outward along the entry road, and the straights have blue edges too; without these limits the car follows them off the ring.
- **Entry gaps:** where the edge is missing (each entry), the car steers a firmer left (*Turn with no line*, −1.0; we ran −1.15) until it sees the edge again. With Kp 0.60, −1.0 is 60 % of full steering.
- **Entry detection:** on the ring the edge in the image leans clearly (its far end is left of its near end: "bend" −0.13 to −0.32); just before an entry it straightens out (−0.05 and up) as it turns away along the entry road. When the bend is above *Entry detection: edge lean* (−0.06), the car takes the gap turn early, before it starts drifting out. On by default; **switch it on or off** with *Entry detection* (Race quick switches or Race settings → Circle following). Off = the car only turns harder once the edge is gone.
- **Ignored:** blue left of 35 % (the island line), white and yellow tape, dark blue (jeans: same hue as the tape but brightness below 50; the tape is 140–220), and **blue on the dark rug** outside the ring (*Ignore blue on dark floor*, 140: a blob is dropped if the floor around it is darker than that; wood is 159–229, the rug 94–133).
- **See what it sees:** switch the camera card to **Lane view**: magenta = blue tape, green = where the edge should be, red = the edge being followed, `LIMITED` = the edge wanted more than the limits allow.
- **Record Lane view** saves that view twice a second on the car (`/home/projects/lane_frames/<time>/`) to look at a run afterwards.
- Keep people out of the camera's view during a run (legs and bags in front of the car were the biggest problem in early tests).

All of these are **live settings** (page → Race settings → *Circle following*). Our final values (about 4 clean circles in a row at 13.5–14 s):

| Setting | Value | Change it when |
|---|---|---|
| Ring turn | −0.5 | circle too big: more negative; too tight: less negative |
| Turn with no line | −1.0 (we ran −1.15) | goes straight out at an entry: more negative (next try −1.3); cuts into the island there: less negative (−0.7 was worse) |
| Entry detection | on | off = only turns harder once the edge is gone |
| Entry detection: edge lean | −0.06 | still drifts out at entries: lower (e.g. −0.09); takes the gap turn on the plain ring: raise |
| Line may ease the turn by | 0.25 | struggles to correct after an entry: raise (0.15 was too little); heads down a straight: lower |
| Line may add left | 0.4 | drifts outward on the ring: raise |
| Blue edge position | 80 % | too close to the edge: raise; too far in: lower |
| Ignore blue on dark floor | 140 | rug still steers the car: raise; tape lost in dim light: lower (0 = off) |

Tune with the car on the track and **Motors off** (or `identify.launch.py`, which runs the camera, marker check, Lane view and page without steering or the VESC).

## The web page (start, stop, watch, tune)

Open **`http://ucsdrobocar-148-08.local:8000`** (or `http://<car IP>:8000`) from any laptop or phone on the laptop's hotspot.

- **Car panel:** **Start car** starts the camera + VESC, waits 15 s, then the race (lane following, markers, lap timer). The car drives once it sees **START** (unless *Motors off* is on). **Stop car** stops driving at once (lane following off, zero throttle; camera + VESC stay on so the next start is quick). **Stop everything** also stops the camera and VESC. A stop also cancels a start that is still warming up. *Recent actions* lists what it did.
- **Timing bar:** this lap's time, lap count, best valid lap, next checkpoint, and a strip S → A → B → C → Goal that lights up in each marker's colour as it is passed (red stripes = lap invalid).
- **Race section:** the lap status (*on track, next A*, **INVALID (B reached before A)**, *Ignored B … still waiting for A*), a badge with the order rule and *Motors off*, quick switches for every on/off setting, **New race** (save this race and start a fresh one, waiting for START, without restarting anything) and **End race** (end the lap timer's race now and hold zero throttle; the programs keep running).
- **Track map** with the markers and the estimated car position, **Laps** table, **Camera** (camera or Lane view) and **Detections** log.
- **Race settings** (tabs *Lap timer*, *Markers*, *Circle following*): see [Race settings](#race-settings-applied-live).
- **Pre-arranged tests** (top bar): walks through the testing document, see [below](#pre-arranged-tests-testing-document).

The map, laps, camera and settings fill in once the race is running. Port 8080 (`race_gui_node`) also shows the whole page on its own while the race runs.

**Starting the server:** it does **not** start by itself yet: after every boot, run `bash ~/start_car_control.sh` on the Pi ([Startup](#startup-any-teammate-from-any-laptop), step 3). Optional, not installed: `bash scripts/install_autostart.sh` from a laptop makes it start about a minute after power-on (one `@reboot` line in the Pi user's crontab, no sudo; boot log `~/car_control_boot.log`; undo: `ssh robocar "crontab -l | grep -v start_car_control | crontab -"`). From a laptop: `ssh robocar 'bash -s' < scripts/start_car_control.sh`. `deploy_to_car.sh` restarts it if it is running (its launches keep running). It starts and stops `ros2 launch` processes the same way the terminal commands below do, and it also shows launches started from a terminal.

## Lap rules

Each lap is Start → A → B → C → Goal, timed from Start to Goal. Between Goal and the next Start the car keeps driving.

**Only valid laps count.** An invalid lap is listed as *completed, invalid (not counted)* with no lap time, the lap counter does not move (the next attempt has the same lap number), and the race ends after N **valid** laps. The results file keeps the invalid lap's raw time as `elapsed_s`.

- **Strict order on (final demo):** only the next marker counts. Any other sighting is ignored (*Ignored B … still waiting for A*), and START / GOAL don't end the lap early: the car keeps circling until it sees the marker it needs. Every finished lap is valid; the lap time includes the extra circles (`extra_circles` in the results). Tested by taking A, then B, C and GOAL off the track: nothing out of order ever counted.
- **Strict order off (testing document):** markers count in any order; a lap is valid only if A, B and C were seen in order and it ended at Goal. A wrong marker makes the lap invalid the moment it counts. If Goal is missed, the next Start closes that lap as invalid ("Goal missed"). A START shown again before any checkpoint of the lap is a repeat (same lap, timer keeps running).
- **Only Start and Goal:** turn off A, B and C (*Checkpoints in a lap* in Race settings). A lap is then START → GOAL and still valid; the map hides the unused markers.

Results are saved after every lap to `/home/projects/race_results/race_<timestamp>.json` and `.csv` inside the container. To copy them to the Pi: `docker cp Hriday:/home/projects/race_results ~/`.

## Pre-arranged tests (testing document)

The page's **Pre-arranged tests** link opens `/tests`, which walks through the 10 tests of the testing document:

1. **Run** on a test sets everything up by itself: saves the test settings (Strict order off, **motors on**, Wait for START on, A/B/C on, 50 laps), starts the car if the race isn't running (~20 s), and starts a fresh race. The car drives once it sees START. Lay out only that test's markers on the track (or hold them up).
2. The step chips tick off as the lap timer gets each marker, with what it did with it (*out of order*, *duplicate*, …).
3. The test is judged as soon as the lap timer finishes the lap (two laps for *Two consecutive laps*), so a marker missed on this lap is never ticked off on the next one; a FAIL lists the markers the lap timer never got. The page then stops the car (zero throttle). **PASS/FAIL** and the *Our result* text stay in the browser; **Copy as Markdown** gives the document's table with *Our result* filled in. **Restore demo settings** puts Strict order back on and the other values as they were.
4. Special cases: **No START** turns Wait for START off (the car must drive without START; take START off the track). **No FINISH** is judged after C and leaves the car driving, still waiting for FINISH: stop it with **Cancel test**. **Repeated markers** needs someone to show START and A to the camera again right after the car passes them.
5. A running test survives switching tabs or reloading the page; **New race** (each Run) also clears the Detections list and re-arms every marker. No markers at hand: **Simulate** S/A/B/C/F buttons (results are marked "simulated").

The same 10 sequences are also unit tests (`test/test_lap_logic.py`), run by every deploy.

## Race settings (applied live)

The **Race settings** card changes settings while everything is running. No restart or redeploy is needed.

- Tabs: **Lap timer** (Race, Checkpoints, Timing), **Markers** (Map, Detection), **Circle following** (Steering, Seeing the blue edge, Recording).
- **Save & apply** saves the values on the car (`/home/projects/race_config/race_settings.json` in the container) and publishes them on `/race/settings` (latched, so nodes started later get them too). The lap manager, marker detector and lane detection switch to them immediately, even mid-race.
- A line under a setting appears only while the car is still applying a new value; hover over a field to see the value the car is using. A dot on a tab means unsaved changes (yellow) or a value still being applied (amber). If a node isn't running, the tab says so once and the values apply when it starts.
- Lowering **Laps** to the number already finished ends the race and stops the car. `race.launch.py laps:=N` sets the lap count for that run, even if another value was saved; saving Laps on the page during the run still changes it.
- Turning **Wait for Start** off makes the car drive as soon as lane following runs.
- Settings never saved keep their `race.yaml` value. **Reset to defaults** deletes the saved file and goes back to `race.yaml`.

Lap timer and marker settings:

| Parameter | Page name | Default | Meaning |
|---|---|---|---|
| `laps_target` | Laps | 3 | circuits before auto-stop |
| `wait_for_start` | Wait for Start | true | zero throttle until the Start marker is seen |
| `strict_order` | Strict order | true | only the next marker counts; others are ignored and the car keeps circling |
| `motors_off` | Motors off (bench test) | false | laps and times work, throttle stays at zero (hold markers up to a parked car) |
| `use_a/b/c` | Checkpoints in a lap | all on | which checkpoints a lap needs |
| `min_lap_s` | Shortest lap | 3.0 | a Start or Goal sooner than this after a lap starts is ignored |
| `cooldown_s` | Repeat window | 3.0 | repeat sightings of a marker within this time count as one pass |
| `min_area_frac` | Min marker size | 0.007 (0.7 % of frame) | raise it if markers count from too far away, lower it if one is missed (0.7 % caught every marker on every circle; START at the start spot can be as small as 0.6 %, so we ran 0.5 %) |
| `confirm_frames` | Frames to confirm | 1 | frames in a row a marker must be seen (a passing marker is often in view for only 1-2 frames, so keep it at 1) |
| `auto_place` | Move map markers automatically | true | learned marker positions move the map markers |

## Startup (any teammate, from any laptop)

Everything below works from any laptop with a terminal (macOS/Linux Terminal, Windows PowerShell or Git Bash). No repo or setup needed. The car is the shared class Pi; ask the team for the `pi` password.

### 1. Power and network
1. Charge the battery (4S LiPo; the page's Battery tile shows 0 % = 14.8 V, 100 % = 16.8 V). A low battery makes the Pi reboot mid-run.
2. Turn on the hotspot the car joins (our laptop's Mobile Hotspot "HELP ME") and connect your laptop or phone to it too.
3. Power on the car and wait ~1 min.

### 2. Log in to the Pi
```bash
ssh pi@ucsdrobocar-148-08.local        # or: ssh pi@192.168.137.175  (Windows/Android often can't resolve .local)
```
"Could not resolve hostname" or a timeout means the Pi is not on the hotspot yet: wait, or power-cycle it.

### 3. Start the car website (once after every boot)
Still on the Pi (not inside the container):
```bash
bash ~/start_car_control.sh
```
It prints "Car control started" (or "already running") and the address. It starts the website detached inside the container, so it keeps running after you log out. Don't start it from inside `docker exec -it Hriday bash`: it dies when you leave that session.

If `~/start_car_control.sh` is missing (new container or Pi), copy it from the repo: `scp scripts/start_car_control.sh pi@ucsdrobocar-148-08.local:~/`. Log: `docker exec Hriday tail /home/projects/car_control.log`.

### 4. Drive from the page
1. Open **`http://192.168.137.175:8000`** (or `http://ucsdrobocar-148-08.local:8000`) on any device on the hotspot.
2. Put the car on the ring, hands clear, START marker not in view.
3. Press **Start car**: camera + VESC start, ~15 s later the race. Check **Motors off** and **Wait for START** in the Lap timer tab first: with both off the car drives as soon as the race is up; with Wait for START on, it drives once it sees START.
4. **Stop car** = lane following off + zero throttle (camera stays on). **Stop everything** = also camera + VESC.

Everyone on the page can press every button (there is no login), so agree who drives.

### Without the page (terminal only)
Two ssh sessions to the Pi, each into the container:
```bash
# terminal 1: camera + VESC
docker start Hriday
docker exec -it Hriday bash
source_ros2
ros2 launch ucsd_robocar_nav2_pkg all_nodes.launch.py

# terminal 2, ~15 s later: lane following, markers, lap timer, page on :8080
docker exec -it Hriday bash
source_ros2
ros2 launch race_checkpoints_pkg race.launch.py            # laps:=1 for a quick test
```
Ctrl+C in terminal 2 stops the race, Ctrl+C in terminal 1 the camera + VESC. The race page is then at `http://192.168.137.175:8080` (no Car panel buttons without step 3).

Don't mix the two ways: if the website started the car, stop it on the page before launching by hand (only one program can use the camera and the VESC).

**Emergency stop:** **Stop car** on the page. Without the page: Ctrl+C the race launch, then send zero throttle in case the VESC is still holding the last command (inside the container, after `source_ros2`):
```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

### Shut down
Press **Stop everything** (or Ctrl+C both launches), then on the Pi: `sudo shutdown -h now`. Wait ~20 s before switching the power off.

### Other launches

| Launch | What it does | Motors |
|---|---|---|
| `race.launch.py` | lane following, markers, lap timer, page on :8080 | on (after START, unless Motors off) |
| `identify.launch.py` | prints every marker the camera sees, Lane view, page | off |
| `demo.launch.py` | fake 3-lap race to try the page (lap 2 skips B) | off (output goes to `/demo/cmd_vel`) |

Quick bench test with the car in the air: `race.launch.py laps:=1`, show Start (wheels spin), then A, B, C, wait 3+ s after Start, show Goal (wheels stop). Only a valid lap counts, so with just Start and Goal first turn off A, B and C (*Checkpoints in a lap*, Lap timer tab).

Notes: everything runs inside the ROS 2 container `Hriday` (ROS 2 Jazzy, `ROS_DOMAIN_ID=8`, set by `source_ros2`'s shell). `node_config.yaml` must have `camera_nav: 0`, because the race launch starts lane following itself.

### For whoever changes the code
From the repo root in Git Bash on a laptop with the `robocar` ssh alias: `bash scripts/deploy_to_car.sh` (copies the package into the container, builds it, runs the unit tests, restarts the website; a running race keeps the old code until it is restarted). Settings and marker positions saved on the page are already on the car. Two patched class nodes live in `car_patches/`, each installed once per container (the original is kept as `*.orig`): `bash scripts/install_vesc_battery.sh` (VESC node: battery voltage for the Battery tile) and `bash scripts/install_camera_640.sh` (OAK-D node: 640x400 instead of 1280x800, see Notes).

## Track map and marker calibration

The map only changes **what the page shows**. It does not affect driving, marker detection or lap timing.

- **Edit markers:** drag the markers to where they really are on the track and save (`/home/projects/race_config/track_layout.json` in the container). Locked while a race is running.
- **Learned positions:** on the ring the car drives at a steady speed, so position is time (`track_calib.py`). One circle = START to START; every marker confirmed in between sits `time since START ÷ circle time` of the way round (counterclockwise). The first circle after a standing start and circles that take more than 1.5x the usual time are skipped; positions are averaged over the last 12 circles. The map shows **dashed circles** where the car saw each marker, and the *Marker calibration* panel lists them.
- **Auto-place** (setting *Move map markers automatically*): after every learned circle the map markers move to the learned spots. **Use learned positions** does it by hand; **Clear** starts again. START stays where you put it.
- **Live car position:** once a circle has been timed, the car on the map is placed from the last marker it passed plus the time since then; before that it is estimated between markers.

What was learned is kept in `/home/projects/race_config/ring_calib.json`, so it survives a restart.

## On a laptop, no car

`python -I scripts/gui_test_server.py`, then open `http://localhost:8080`: a simulated race with the real lap logic and layout code (Python standard library only, no ROS). Options: `--manual` (no driving; feed markers with the Pre-arranged tests' Simulate buttons), `--calib-demo` (markers "really" elsewhere, to watch the calibration learn them). The Car panel needs `car_control.py` (port 8000) and shows "not answering" without it.

Unit tests (also run by `deploy_to_car.sh`): `test/test_lap_logic.py`, `test_race_settings.py`, `test_track_calib.py`, and `test_lane_vision.py` (needs OpenCV).

## Notes

- The container was created with `ROS_DOMAIN_ID=T08`, which is not a number. `~/.bashrc` overrides it to `8`, so interactive shells work. Scripts must `export ROS_DOMAIN_ID=8`.
- The OAK-D node publishes `camera/color/image_0` unless launched with `topic_name:=/camera/color/image_raw` (as `all_nodes` and `identify.launch.py` do).
- Camera subscriptions must use RELIABLE QoS: frames are large and best-effort dropped ~90 % of them.
- Our OAK-D connects at USB 2 (480 Mbit/s) with the current cable. At 1280x800 (3 MB a frame) that gave only 2-4 fps after a while, so the camera now sends 640x400: the same view and the same size all our nodes work at, ~13 fps. A USB 3 cable would add headroom.
- In a race the page's camera view is drawn by `checkpoint_detector_node` (`/race/view/compressed`, only while someone watches, plus `/race/visible`); the page server has no camera subscription of its own (`own_camera: False`). identify/demo launches still use their own.

## Known limitations

- Strong window glare can wash out the blue tape at one corner of the ring; close the blinds.
- If the car arrives wide at one entry road it can still drive onto it (next step: *Turn with no line* −1.3).
- Marker learning (auto-place) can learn wrong circle times if the car sits at START with START in view before driving; press **Clear** in the Marker calibration panel if the map stops updating.
