#!/usr/bin/env python3
"""Offline check of the chapter 23 tracking law (no simulation): yolo_human_tracking turns the drone
towards the person instead of sliding sideways, stops turning soon after the last detection and
hovers 2 s after it."""
import sys

import rclpy
from rclpy.duration import Duration
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from xtdrone_py.yolo import HumanTracking

rclpy.init()
t = HumanTracking("offline_check", 0)  # own topic namespace: a running simulation is not disturbed
t.height = t.target_height = 5.0


def see(u, v):
    """The twist after a person detection centred at pixel (u, v) of the 640 x 360 image."""
    d = Detection2D()
    d.bbox.center.position.x, d.bbox.center.position.y = float(u), float(v)
    h = ObjectHypothesisWithPose()
    h.hypothesis.class_id = "person"
    d.results.append(h)
    t.detections(Detection2DArray(detections=[d]))
    return t.twist


def after(seconds):
    """The control loop `seconds` after the last detection."""
    t.last_seen = t.get_clock().now() - Duration(seconds=seconds)
    t.loop()
    return t.twist


w = see(420, 120)  # right of the center and above it (farther away)
assert w.angular.z < 0 and w.linear.y == 0 and w.linear.x > 0, w   # turn right, fly forward
w = see(220, 120)
assert w.angular.z > 0 and w.linear.y == 0, w                      # turn left
w = see(320, 120)
assert w.angular.z == 0, w                                         # straight ahead
assert abs(see(640, 180).angular.z) == t.max_yaw_rate              # limited

see(420, 120)
w = after(0.3)
assert w.angular.z < 0 and w.linear.x > 0, w                       # between two detections: keep going
forward = w.linear.x
w = after(1.0)
assert w.angular.z == 0 and w.linear.x == forward, w               # no new detection: stop turning
w = after(2.5)
assert (w.linear.x, w.angular.z) == (0, 0) and t.last_seen is None  # lost: hover

t.destroy_node()
rclpy.shutdown()
print("PASS human_tracking")
sys.exit(0)
