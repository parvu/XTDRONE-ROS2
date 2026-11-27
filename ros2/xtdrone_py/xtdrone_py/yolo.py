"""Target detection and tracking with a gimbal camera (chapter 23).

  ros2 run xtdrone_py gimbal_control typhoon_h480 0 [--pitch -60]   # sensing/gimbal/gimbal_control.py;
      keeps the camera on the first "person" of /<v>/detections as the drone tilts and rolls
  ros2 run xtdrone_py yolo_detection typhoon_h480 0                  # darknet_ros (YOLO) -> vision_msgs
  ros2 run xtdrone_py yolo_human_tracking typhoon_h480 0             # control/yolo_human_tracking.py

yolo_detection runs YOLOv4-tiny (COCO, the Darknet network family of darknet_ros) without a darknet
build: on an NVIDIA GPU with PyTorch (yolo_torch.py, scripts/install_yolo_gpu.sh) if available, else with
OpenCV's DNN module on the CPU. Weights: ~/.cache/xtdrone/yolo (downloaded on first use,
or --weights/--cfg). Detections: /<v>/detections (vision_msgs/Detection2DArray, class names from
coco.names, e.g. "person"), annotated image /<v>/detections/image.
"""
import argparse
import math
import os
import urllib.request

import numpy as np
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float64, String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from xtdrone_py.common import run
from xtdrone_py.yolo_torch import Darknet, torch_cuda

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None

YOLO_DIR = os.path.expanduser("~/.cache/xtdrone/yolo")
YOLO_FILES = {
    "yolov4-tiny.weights": "https://github.com/AlexeyAB/darknet/releases/download/darknet_yolo_v4_pre/yolov4-tiny.weights",
    "yolov4-tiny.cfg": "https://raw.githubusercontent.com/AlexeyAB/darknet/master/cfg/yolov4-tiny.cfg",
    "coco.names": "https://raw.githubusercontent.com/AlexeyAB/darknet/master/data/coco.names",
}
CAMERA = {"typhoon_h480": "cgo3_camera/image_raw", "iris": "camera/image_raw"}


def yolo_files():
    os.makedirs(YOLO_DIR, exist_ok=True)
    for name, url in YOLO_FILES.items():
        path = os.path.join(YOLO_DIR, name)
        if not os.path.isfile(path) or os.path.getsize(path) == 0:
            print(f"downloading {url}", flush=True)
            urllib.request.urlretrieve(url, path)
    return [os.path.join(YOLO_DIR, n) for n in ("yolov4-tiny.cfg", "yolov4-tiny.weights", "coco.names")]


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def pitch_of(q):
    x, y, z, w = q
    return math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))


class Yolo:
    """YOLOv4-tiny on a BGR image: list of (class_name, score, x_min, y_min, x_max, y_max)."""

    # Search for a lost person: a WINDOW px square around the last seen one, rotated by ANGLES (deg), for up
    # to MEMORY images. From a drone looking down with a wide-angle camera a person off-center leans by
    # 30-60 deg and YOLO misses them: on the turn of the outdoor1 pedestrian the full image missed them in
    # 6 saved frames that showed them, the rotated window found them in 5. Rotating the whole image instead
    # was slower and reported a far-off look-alike, which the drone then flew to.
    WINDOW, ANGLES, MEMORY, NEAR_SIZE = 224, (45, -45), 10, (416, 416)

    def __init__(self, cfg, weights, names, conf=0.4, nms=0.4, size=(960, 544)):
        # Network input. The typhoon's gimbal camera is 640 x 360 with a 115 deg field of view: a pedestrian
        # 10 m away is about 45 px tall, too small for YOLOv4-tiny at the usual 416 x 416 (no detection);
        # 960 x 544 (16:9, multiples of 32) finds it with score 0.95.
        self.model, self.near_model, self.device = self.load(cfg, weights, tuple(size))
        self.names = [n.strip() for n in open(names) if n.strip()]
        self.conf, self.nms = conf, nms
        self.last, self.misses = None, 0  # center of the last person seen, images since

    def load(self, cfg, weights, size):
        """(model for the full image, model for the search window, device): on an NVIDIA GPU with PyTorch
        (scripts/install_yolo_gpu.sh) if possible, else with OpenCV on the CPU."""
        torch = torch_cuda()
        if torch is not None:
            try:
                net = Darknet(torch, cfg, weights)
                return net.detector(size), net.detector(self.NEAR_SIZE), torch.cuda.get_device_name(0)
            except (ValueError, RuntimeError) as e:  # unsupported layer, out of GPU memory
                print(f"YOLO on the GPU failed ({e}): using the CPU", flush=True)
        models = []
        for wh in (size, self.NEAR_SIZE):
            model = cv2.dnn_DetectionModel(cv2.dnn.readNetFromDarknet(cfg, weights))
            model.setInputParams(size=wh, scale=1 / 255.0, swapRB=True)
            models.append(model)
        return (*models, "CPU")

    def detect(self, bgr):
        out = self.detect_upright(bgr)
        person = next((d for d in out if d[0] == "person"), None)
        if person is None and self.last is not None:
            person = self.search(bgr, *self.last)
            if person:
                out.append(person)
        if person:
            self.last, self.misses = ((person[2] + person[4]) / 2, (person[3] + person[5]) / 2), 0
        elif self.last is not None:
            self.misses += 1
            if self.misses >= self.MEMORY:
                self.last = None
        return out

    def search(self, bgr, u, v):
        """A person in a rotated window around (u, v), as a box in the full image, or None."""
        side = self.WINDOW
        for angle in self.ANGLES:
            # rotate about (u, v) and move it to the window's center (black outside the image)
            m = cv2.getRotationMatrix2D((u, v), angle, 1.0)
            m[:, 2] += (side / 2 - u, side / 2 - v)
            back = cv2.invertAffineTransform(m)
            for name, score, x0, y0, x1, y1 in self.detect_upright(cv2.warpAffine(bgr, m, (side, side)), True):
                if name == "person":
                    # the box keeps its size; its center goes back to the full image
                    cx, cy = back @ ((x0 + x1) / 2, (y0 + y1) / 2, 1)
                    x, y = round(cx - (x1 - x0) / 2), round(cy - (y1 - y0) / 2)
                    return (name, score, x, y, x + x1 - x0, y + y1 - y0)
        return None

    def detect_upright(self, bgr, near=False):
        model = self.near_model if near else self.model
        classes, scores, boxes = model.detect(bgr, self.conf, self.nms)
        out = []
        for c, s, (x, y, w, h) in zip(np.array(classes).ravel(), np.array(scores).ravel(), boxes):
            out.append((self.names[int(c)], float(s), int(x), int(y), int(x + w), int(y + h)))
        return out


class YoloDetection(Node):

    def __init__(self, vtype, vid, cfg=None, weights=None, names=None, rate=5.0, size=(960, 544)):
        n = f"{vtype}_{vid}"
        super().__init__(f"yolo_detection_{n}")
        if cfg is None:
            cfg, weights, names = yolo_files()
        self.yolo = Yolo(cfg, weights, names, size=size)
        self.image = None
        self.create_subscription(Image, f"/{n}/{CAMERA.get(vtype, 'camera/image_raw')}",
                                 lambda m: setattr(self, "image", m), qos_profile_sensor_data)
        self.pub = self.create_publisher(Detection2DArray, f"/{n}/detections", 1)
        self.image_pub = self.create_publisher(Image, f"/{n}/detections/image", 1)
        self.create_timer(1.0 / rate, self.process)
        print(f"{n}: YOLOv4-tiny on {CAMERA.get(vtype, 'camera/image_raw')}, running on {self.yolo.device}",
              flush=True)

    def process(self):
        if self.image is None:
            return
        m, self.image = self.image, None
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        bgr = np.ascontiguousarray(a[:, :, ::-1]) if m.encoding == "rgb8" else a.copy()
        out = Detection2DArray(header=m.header)
        for name, score, x0, y0, x1, y1 in self.yolo.detect(bgr):
            d = Detection2D(header=m.header)
            d.bbox.center.position.x, d.bbox.center.position.y = (x0 + x1) / 2.0, (y0 + y1) / 2.0
            d.bbox.size_x, d.bbox.size_y = float(x1 - x0), float(y1 - y0)
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id, h.hypothesis.score = name, score
            d.results.append(h)
            out.detections.append(d)
            cv2.rectangle(bgr, (x0, y0), (x1, y1), (0, 0, 255), 2)
            cv2.putText(bgr, f"{name} {score:.2f}", (x0, max(0, y0 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
        self.pub.publish(out)
        self.image_pub.publish(Image(header=m.header, height=bgr.shape[0], width=bgr.shape[1], encoding="bgr8",
                                     step=bgr.shape[1] * 3, data=bgr.tobytes()))


def gimbal_focus(err, base, body_roll, kp=0.002):
    """Gimbal joint targets (pitch, roll, yaw) that keep the person bbox centered.

    err is the bbox center minus the image center (u - 320, v - 180), None when no person is in
    view. The camera joint turns about -y (positive = up), the yaw joint about +z (positive = left)
    and the roll joint about -x upstream of the pitch, so roll_cmd = body roll cancels the body
    roll's disturbance on the view directly; the yaw/pitch P terms on the image error absorb the
    body pitch and yaw as the drone tilts to follow."""
    roll = max(-0.785, min(0.785, body_roll))
    if err is None:
        return base, roll, 0.0
    u, v = err
    yaw = max(-math.pi, min(math.pi, -kp * u))
    pitch = max(-1.05, min(2.09, base - kp * v))
    return pitch, roll, yaw


class GimbalControl(Node):
    """Keeps the gimbal camera on the detected person as the drone tilts and rolls to follow it,
    and publishes the camera orientation (/xtdrone/<v>/cam_pose).

    Holds the --pitch angle while no person is in view; when one is, gimbal_focus() turns the
    joints to keep its bbox centered. ROS 1 used MAVROS mount control and read the camera link
    from Gazebo; here the gimbal joints are commanded directly (/<v>/gimbal/*_cmd) and the camera
    orientation is body attitude x the live gimbal pitch."""

    def __init__(self, vtype, vid, pitch_deg=-60.0, kp=0.002):
        n = f"{vtype}_{vid}"
        super().__init__(f"gimbal_control_{n}")
        # XTDrone's pitch -60 = 60 deg down. The cgo3 camera joint turns about -y, so a positive
        # angle tilts the camera up and the joint takes minus the downward angle (limits -1.05 .. 2.09)
        self.base = max(-1.05, min(2.09, math.radians(pitch_deg)))
        self.kp = kp
        self.pitch, self.roll, self.yaw = self.base, 0.0, 0.0
        self.err, self.last_seen = None, None
        self.pitch_pub = self.create_publisher(Float64, f"/{n}/gimbal/pitch_cmd", 1)
        self.roll_pub = self.create_publisher(Float64, f"/{n}/gimbal/roll_cmd", 1)
        self.yaw_pub = self.create_publisher(Float64, f"/{n}/gimbal/yaw_cmd", 1)
        self.cam_pub = self.create_publisher(PoseStamped, f"/xtdrone/{n}/cam_pose", 1)
        self.pose = None
        self.create_subscription(PoseStamped, f"/{n}/mavros/local_position/pose", lambda m: setattr(self, "pose", m),
                                 qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, f"/{n}/detections", self.detections, 1)
        self.create_timer(1.0 / 30.0, self.loop)
        print(f"{n}: Gimbal control", flush=True)

    def detections(self, msg):
        for d in msg.detections:
            if d.results and d.results[0].hypothesis.class_id == "person":
                self.err = (d.bbox.center.position.x - 320.0, d.bbox.center.position.y - 180.0)
                self.last_seen = self.get_clock().now()
                break

    def loop(self):
        body_roll = 0.0
        if self.pose is not None:
            o = self.pose.pose.orientation
            body_roll = math.atan2(2 * (o.w * o.x + o.y * o.z), 1 - 2 * (o.x * o.x + o.y * o.y))
        if self.last_seen is not None and (self.get_clock().now() - self.last_seen).nanoseconds < 1e9:
            err = self.err
        else:
            err = None
        self.pitch, self.roll, self.yaw = gimbal_focus(err, self.base, body_roll, self.kp)
        self.pitch_pub.publish(Float64(data=self.pitch))
        self.roll_pub.publish(Float64(data=self.roll))
        self.yaw_pub.publish(Float64(data=self.yaw))
        if self.pose is None:
            return
        o = self.pose.pose.orientation
        d = -self.pitch  # pitch down about +y (FLU)
        g = (0.0, math.sin(d / 2), 0.0, math.cos(d / 2))
        q = quat_mul((o.x, o.y, o.z, o.w), g)
        cam = PoseStamped()
        cam.header.stamp = self.get_clock().now().to_msg()
        cam.header.frame_id = "map"
        cam.pose.position = self.pose.pose.position
        cam.pose.orientation.x, cam.pose.orientation.y, cam.pose.orientation.z, cam.pose.orientation.w = q
        self.cam_pub.publish(cam)


class HumanTracking(Node):
    """Image-based visual servoing towards the first "person" detection (yolo_human_tracking.py).

    Unlike the ROS 1 script, which slid sideways and kept its heading, the drone turns towards the
    person and flies after them: after a corner it ends up behind them again, the view YOLO detects
    best (seen from the side it lost the outdoor1 pedestrian)."""

    def __init__(self, vtype, vid, width=640, height=360, fx=205.46963709898583, fy=205.46963709898583):
        n = f"{vtype}_{vid}"
        super().__init__(f"yolo_human_tracking_{n}")
        self.u_center, self.v_center, self.fx, self.fy = width / 2, height / 2, fx, fy
        self.Kp_xy, self.Kp_z = 0.5, 1.0
        # yaw rate (rad/s) per px of horizontal image error, its limit, and for how long (s) one detection
        # may turn the drone: held until the 2 s hover it would swing far past the person
        self.Kp_yaw, self.max_yaw_rate, self.yaw_time = 0.005, 0.6, 0.5
        self.height = None
        self.target_height = None
        self.theta = math.radians(60)
        self.twist = Twist()
        self.cmd = ""
        self.last_seen = None
        self.create_subscription(Detection2DArray, f"/{n}/detections", self.detections, 1)
        self.create_subscription(PoseStamped, f"/{n}/mavros/local_position/pose", self.local_pose,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseStamped, f"/xtdrone/{n}/cam_pose", self.cam_pose, 1)
        self.vel_pub = self.create_publisher(Twist, f"/xtdrone/{n}/cmd_vel_flu", 1)
        self.cmd_pub = self.create_publisher(String, f"/xtdrone/{n}/cmd", 1)
        self.create_timer(1.0 / 60.0, self.loop)

    def local_pose(self, m):
        self.height = m.pose.position.z
        if self.target_height is None:
            self.target_height = self.height

    def cam_pose(self, m):
        o = m.pose.orientation
        self.theta = pitch_of((o.x, o.y, o.z, o.w))

    def detections(self, msg):
        for d in msg.detections:
            if not d.results or d.results[0].hypothesis.class_id != "person" or self.height is None:
                continue
            theta = max(self.theta, 0.1)
            z = self.height / math.sin(theta)
            u_ = d.bbox.center.position.x - self.u_center
            v_ = d.bbox.center.position.y - self.v_center
            v_vel = -self.Kp_xy * v_
            x_vel = v_vel * z / (v_ * math.cos(theta) + self.fy * math.sin(theta))
            self.twist = Twist()
            self.twist.linear.x = x_vel
            self.twist.angular.z = max(-self.max_yaw_rate, min(self.max_yaw_rate, -self.Kp_yaw * u_))
            self.twist.linear.z = self.Kp_z * (self.target_height - self.height)
            self.cmd = ""
            self.last_seen = self.get_clock().now()
            print("find human", flush=True)
            break

    def loop(self):
        if self.last_seen is not None:
            age = (self.get_clock().now() - self.last_seen).nanoseconds / 1e9
            if age > 2.0:
                self.twist, self.cmd, self.last_seen = Twist(), "HOVER", None
                print("HOVER", flush=True)
            elif age > self.yaw_time:
                self.twist.angular.z = 0.0
        self.vel_pub.publish(self.twist)
        self.cmd_pub.publish(String(data=self.cmd))
        self.cmd = ""


def _args(argv, prog, extra=None):
    ap = argparse.ArgumentParser(prog=prog)
    ap.add_argument("vehicle_type")
    ap.add_argument("vehicle_id", type=int)
    if extra:
        extra(ap)
    return ap.parse_args(argv)


def detection_main():
    def make(argv):
        a = _args(argv, "yolo_detection", lambda ap: (ap.add_argument("--cfg"), ap.add_argument("--weights"),
                                                     ap.add_argument("--names"), ap.add_argument("--rate", type=float,
                                                                                                 default=5.0),
                                                     ap.add_argument("--size", default="960x544",
                                                                     help="network input WxH, multiples of 32")))
        w, h = (int(v) for v in a.size.lower().split("x"))
        return YoloDetection(a.vehicle_type, a.vehicle_id, a.cfg, a.weights, a.names, a.rate, (w, h))
    run(make)


def gimbal_main():
    def make(argv):
        a = _args(argv, "gimbal_control", lambda ap: (ap.add_argument("--pitch", type=float, default=-60.0),
                                                      ap.add_argument("--kp", type=float, default=0.002,
                                                                      help="rad of joint per px of image error")))
        return GimbalControl(a.vehicle_type, a.vehicle_id, a.pitch, a.kp)
    run(make)


def tracking_main():
    def make(argv):
        a = _args(argv, "yolo_human_tracking")
        return HumanTracking(a.vehicle_type, a.vehicle_id)
    run(make)
