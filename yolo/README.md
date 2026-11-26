# YOLO object detection (separate deliverable)

Live object detection on the car's OAK-D camera with **YOLO-World**, an open-vocabulary YOLO.
You name the objects in text (for example "xbox controller"), so no training is needed.

The camera video runs at full speed and the latest bounding boxes are drawn on every frame,
while YOLO runs in a background thread. The result looks like one continuous stream, even
though the detector is slower than the camera. Recordings are written at a fixed frame rate
and play back at real-time speed.

## Setup (once, inside the `Hriday` container)

YOLO lives in its own virtual environment, so it can't change the Python packages ROS uses.

```bash
cd /home/projects
python3 -m venv --without-pip --system-site-packages yolo_venv   # this container's python has no ensurepip
curl -sS https://bootstrap.pypa.io/get-pip.py -o /tmp/get-pip.py && yolo_venv/bin/python /tmp/get-pip.py
yolo_venv/bin/pip install --no-cache-dir ultralytics numpy==1.26.4   # keep numpy 1.x for ROS cv_bridge
```

Copy `yolo_detect.py` to `/home/projects/yolo/`.

## Run

Terminal 1 (camera):

```bash
ros2 launch ucsd_robocar_sensor2_pkg camera_oakd.launch.py topic_name:=/camera/color/image_raw
```

Terminal 2 (detector):

```bash
cd /home/projects/yolo
/home/projects/yolo_venv/bin/python yolo_detect.py                  # live view only
/home/projects/yolo_venv/bin/python yolo_detect.py --record 30      # and record a 30 s MP4
```

- Live view: `http://<car IP>:8081` (on the HELP ME hotspot: http://192.168.137.175:8081).
- Recordings: `/home/projects/yolo_videos/yolo_<timestamp>.mp4`. Copy them out with `docker cp Hriday:/home/projects/yolo_videos ~/`.
- Default objects: water bottle, computer mouse, xbox controller. Change them with `--classes "xbox controller" "cell phone"`.
- Lower `--conf` if the controller is missed; raise it if other things get boxed.
