"""Live YOLO object detection on the robocar's OAK-D camera, with browser view and MP4 recording.

Reads /camera/color/image_raw (start the camera first), runs YOLO-World (open-vocabulary YOLO:
you name the objects in text, no training) in a background thread, and draws the most recent
boxes on every camera frame, so the video stays smooth even though YOLO runs slower.

  /home/projects/yolo_venv/bin/python yolo_detect.py                      # live view only
  /home/projects/yolo_venv/bin/python yolo_detect.py --record 30          # also save a 30 s MP4
  /home/projects/yolo_venv/bin/python yolo_detect.py --classes "xbox controller" "water bottle"

Live view: http://<car>:8081
"""
import argparse
import os
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

CAMERA_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
PALETTE = [(60, 200, 60), (255, 160, 40), (40, 120, 255), (220, 80, 220), (0, 200, 220)]


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--classes', nargs='+', default=['water bottle', 'computer mouse', 'xbox controller'], help='objects to detect (text)')
    p.add_argument('--model', default='world_bottle_mouse_xbox.pt',
                   help='YOLO-World weights (default: pre-built with the 3 default classes; '
                        'build it with: YOLO("yolov8s-worldv2.pt").set_classes([...]) then .save())')
    p.add_argument('--conf', type=float, default=0.15, help='confidence threshold')
    p.add_argument('--imgsz', type=int, default=480, help='YOLO input size (smaller = faster)')
    p.add_argument('--record', type=float, default=0, help='record this many seconds to MP4 (0 = off)')
    p.add_argument('--fps', type=float, default=15, help='frame rate of the recorded video')
    p.add_argument('--out', default='/home/projects/yolo_videos', help='folder for recordings')
    p.add_argument('--port', type=int, default=8081)
    p.add_argument('--topic', default='/camera/color/image_raw')
    p.add_argument('--width', type=int, default=960, help='width of the shown/recorded video')
    return p.parse_args()


class State:
    def __init__(self):
        self.lock = threading.Condition()
        self.frame = None          # latest camera frame (BGR, resized)
        self.frame_seq = 0
        self.boxes = []            # latest detections: (x1, y1, x2, y2, name, conf) in frame coords
        self.det_fps = 0.0
        self.cam_fps = 0.0
        self.jpeg = None
        self.jpeg_seq = 0
        self.annotated = None
        self.running = True
        self.recording = False


def annotate(frame, st, classes):
    out = frame.copy()
    for (x1, y1, x2, y2, name, conf) in st.boxes:
        color = PALETTE[classes.index(name) % len(PALETTE)] if name in classes else PALETTE[0]
        cv2.rectangle(out, (x1, y1), (x2, y2), color, 3)
        label = f'{name} {conf:.2f}'
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)
        ty = max(y1, th + 10)
        cv2.rectangle(out, (x1, ty - th - 10), (x1 + tw + 8, ty), color, -1)
        cv2.putText(out, label, (x1 + 4, ty - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    hud = f'YOLO-World: {", ".join(classes)} | camera {st.cam_fps:.0f} fps | detector {st.det_fps:.1f} fps'
    if st.recording:
        hud += ' | REC'
    cv2.putText(out, hud, (10, out.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4)
    cv2.putText(out, hud, (10, out.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
    if st.recording:
        cv2.circle(out, (out.shape[1] - 25, 25), 10, (0, 0, 255), -1)
    return out


def detector_loop(st, args):
    from ultralytics import YOLO
    model = YOLO(args.model)
    if [model.names[i] for i in sorted(model.names)] != list(args.classes):
        model.set_classes(args.classes)     # needs the CLIP text encoder (downloads once)
    print(f'[yolo] model ready, detecting: {args.classes}', flush=True)
    seq, n, t0 = -1, 0, time.monotonic()
    while st.running:
        with st.lock:
            st.lock.wait_for(lambda: st.frame_seq != seq or not st.running, timeout=1.0)
            if st.frame is None or st.frame_seq == seq:
                continue
            seq, frame = st.frame_seq, st.frame
        res = model.predict(frame, imgsz=args.imgsz, conf=args.conf, verbose=False)[0]
        boxes = []
        for b in res.boxes:
            x1, y1, x2, y2 = (int(v) for v in b.xyxy[0].tolist())
            name = res.names[int(b.cls)]
            boxes.append((x1, y1, x2, y2, name, float(b.conf)))
        with st.lock:
            st.boxes = boxes
        n += 1
        if time.monotonic() - t0 >= 2:
            st.det_fps, n, t0 = n / (time.monotonic() - t0), 0, time.monotonic()


def recorder_loop(st, args):
    """Writes the latest annotated frame at a fixed rate -> constant, real-time-speed video."""
    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, f'yolo_{datetime.now().strftime("%Y%m%d_%H%M%S")}.mp4')
    while st.running and st.annotated is None:
        time.sleep(0.1)
    h, w = st.annotated.shape[:2]
    writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'mp4v'), args.fps, (w, h))
    st.recording = True
    print(f'[rec] recording {args.record:.0f} s to {path}', flush=True)
    period, t_start = 1.0 / args.fps, time.monotonic()
    k = 0
    while st.running and time.monotonic() - t_start < args.record:
        target = t_start + k * period
        delay = target - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        writer.write(st.annotated)
        k += 1
    writer.release()
    st.recording = False
    print(f'[rec] saved {k} frames ({k / args.fps:.1f} s) to {path}', flush=True)


def make_handler(st):
    page = (b'<!doctype html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">'
            b'<title>YOLO Live</title><style>body{margin:0;background:#111;color:#eee;font-family:system-ui;'
            b'text-align:center}img{max-width:100%;height:auto}</style></head><body>'
            b'<h3>YOLO live detection</h3><img src="/stream.mjpg"></body></html>')

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path.startswith('/stream.mjpg'):
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.end_headers()
                seq = -1
                try:
                    while st.running:
                        with st.lock:
                            st.lock.wait_for(lambda: st.jpeg_seq != seq, timeout=2.0)
                            if st.jpeg_seq == seq:
                                continue
                            seq, jpg = st.jpeg_seq, st.jpeg
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                         + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
                except OSError:
                    pass
            else:
                self.send_response(200)
                self.send_header('Content-Type', 'text/html')
                self.end_headers()
                self.wfile.write(page)
    return H


class CameraNode(Node):
    def __init__(self, st, args):
        super().__init__('yolo_detect')
        self.st, self.args, self.bridge = st, args, CvBridge()
        self.n, self.t0 = 0, time.monotonic()
        self.create_subscription(Image, args.topic, self.on_image, CAMERA_QOS)

    def on_image(self, msg):
        st, args = self.st, self.args
        f = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        h, w = f.shape[:2]
        if w != args.width:
            f = cv2.resize(f, (args.width, int(h * args.width / w)))
        with st.lock:
            st.frame = f
            st.frame_seq += 1
            st.lock.notify_all()
        ann = annotate(f, st, args.classes)
        ok, buf = cv2.imencode('.jpg', ann, [cv2.IMWRITE_JPEG_QUALITY, 75])
        with st.lock:
            st.annotated = ann
            if ok:
                st.jpeg, st.jpeg_seq = buf.tobytes(), st.jpeg_seq + 1
            st.lock.notify_all()
        self.n += 1
        if time.monotonic() - self.t0 >= 2:
            st.cam_fps, self.n, self.t0 = self.n / (time.monotonic() - self.t0), 0, time.monotonic()


def main():
    args = parse_args()
    st = State()
    threading.Thread(target=detector_loop, args=(st, args), daemon=True).start()
    srv = ThreadingHTTPServer(('0.0.0.0', args.port), make_handler(st))
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f'[web] live view on http://<car>:{args.port}', flush=True)
    rec = None
    if args.record > 0:
        rec = threading.Thread(target=recorder_loop, args=(st, args), daemon=True)
        rec.start()
    rclpy.init()
    node = CameraNode(st, args)
    try:
        while rclpy.ok() and (rec is None or rec.is_alive()):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        st.running = False
        if rec is not None:
            rec.join(timeout=5)
        srv.shutdown()
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
