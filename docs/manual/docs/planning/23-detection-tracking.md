# 23. Target detection and tracking

!!! success "Ported and tested"
    Package `xtdrone_py` (`yolo.py`): `gimbal_control`, `yolo_detection` and `yolo_human_tracking`, the ports of
    `gimbal_control.py`, `darknet_ros` and `yolo_human_tracking.py`. Test: `scripts/tests/run_chapter_tests.sh
    ch23`: a `typhoon_h480` in `outdoor1` hovers at 5 m with its gimbal camera 60° down, YOLO finds the walking
    pedestrian, and the visual servo follows it (about 33–41 m along the street).

## Run

### Automatic flight, Gazebo camera following the typhoon, which follows the human

Run `source scripts/xtdrone_env.sh` in each terminal, from the repository root. Install the GUI layout once
(`outdoor1` without the Entity tree and the Component inspector):

```bash
mkdir -p ~/.gz && cp ros2/xtdrone_bringup/config/ch23_follow_gui.config ~/.gz/
```

Start the simulation in the first terminal:

```bash
ros2 launch xtdrone_bringup xtdrone.launch.py scenario:=outdoor1 communication:=basic gui_config:=~/.gz/ch23_follow_gui.config follow:=typhoon_h480_0
```

When the Gazebo window shows the drone, start the rest in a second terminal:

```bash
ros2 run xtdrone_py gimbal_control typhoon_h480 0 &
ros2 run xtdrone_py yolo_detection typhoon_h480 0 &
/usr/bin/python3 scripts/tests/yolo_tracking_test.py
```

The script takes off to 5 m, starts `yolo_human_tracking` and keeps tracking until **Ctrl-C**, which lands the
typhoon. No step has a time limit; `--timed` (used by the chapter tests) adds the limits and lands after the checks.
Stop the two background nodes with `kill %1 %2`.

- `gui_config:=` loads a Gazebo GUI configuration file instead of the world's `<gui>`.
- `follow:=` makes the GUI camera follow a model, 6 m behind and 3 m above it. The request is sent 10 s after the
  GUI starts; if the GUI needs longer, send it by hand:

```bash
gz topic -t /gui/track -m gz.msgs.CameraTrack -p 'track_mode: FOLLOW, follow_target: {name: "typhoon_h480_0"}, follow_offset: {x: -6, y: 0, z: 3}, follow_pgain: 1.0'
```

### Manual flight

```bash
# 1. outdoor1 with a typhoon_h480 at the origin, beside the pedestrian's path (y = 3)
ros2 launch xtdrone_bringup xtdrone.launch.py scenario:=outdoor1 communication:=basic
# 2. gimbal 60 deg down, and YOLO on the gimbal camera
ros2 run xtdrone_py gimbal_control typhoon_h480 0 --pitch -60
ros2 run xtdrone_py yolo_detection typhoon_h480 0
# 3. take off to about 5 m with the keyboard and hover, then start the tracking
ros2 run xtdrone_py multirotor_keyboard_control typhoon_h480 1 vel
ros2 run xtdrone_py yolo_human_tracking typhoon_h480 0
```

- **`gimbal_control`** commands the gimbal joints (`/typhoon_h480_0/gimbal/pitch_cmd`, `roll_cmd`, `yaw_cmd`)
  and publishes the camera orientation (body attitude × gimbal pitch) on `/xtdrone/typhoon_h480_0/cam_pose`.
  It holds `--pitch` while no person is in `/typhoon_h480_0/detections`; when one is, a P controller
  (`--kp`, rad per px) turns yaw and pitch to keep the bbox centered and the roll joint cancels the body
  roll, so the camera keeps focus on the person as the drone tilts and rolls to follow it.
  Check without simulation: `python3 scripts/tests/gimbal_focus_test.py`.
- **`yolo_detection`** runs YOLOv4-tiny (COCO classes, the Darknet network family of `darknet_ros`) without a
  darknet build, on the GPU if set up (below), else with OpenCV's DNN module on the CPU; its start-up line says
  which. The weights are downloaded to `~/.cache/xtdrone/yolo` on
  first use (`--cfg`, `--weights`, `--names` select others). When the person it was seeing disappears, it
  searches a 224 px window around their last position, rotated by +45° and −45°, for the next 10 images: seen
  from above with this wide-angle camera, a person off-center leans too far for YOLO, typically when the
  pedestrian turns a corner. Detections go to `/typhoon_h480_0/detections`
  (`vision_msgs/Detection2DArray`), and an annotated image to `/typhoon_h480_0/detections/image`.
  Check without simulation: `python3 scripts/tests/yolo_rotate_test.py`.
- **`yolo_human_tracking`** steers towards the first `person` detection through
  `/xtdrone/typhoon_h480_0/cmd_vel_flu`: the forward speed comes from the image-based visual servo of the ROS 1
  script, and the drone turns (yaw rate, 0.005 rad/s per pixel of horizontal error, at most 0.6 rad/s) to keep
  the person ahead. The ROS 1 script slid sideways and kept its heading; turning with the person keeps the view
  from behind, which YOLO detects far better than the side view after a corner. It stops turning 0.5 s after the
  last detection and hovers after 2 s. Check without simulation: `python3 scripts/tests/human_tracking_test.py`.

The pedestrian of `outdoor1` waits: `xtdrone.launch.py` starts `xtdrone_py actor_walker` for every actor whose
`ActorMotion` plugin has a `<walk_loop>` (the converter moved the waypoints of the Classic `<script>` there and
removed the script, which gz-sim would otherwise play against `ActorMotion`). The walker opens its gate once the
drone is above 2 m (`mavros/local_position`) and `yolo_detection` and `yolo_human_tracking` are running, then walks
the loop forever, moving to the next waypoint only when it has reached the current one: along y = 3 from x = 0 to 41, around the block and back, so it is in view within seconds.
The script actors of `outdoor4` wait the same way and stand still while no YOLO nodes run for that world's vehicle.

!!! note "Changes from the ROS 1 version"
    - `darknet_ros` (YOLOv3 on darknet) → YOLOv4-tiny with OpenCV DNN, so no CUDA build is needed. The network
      input is 960 × 544 (`--size`): the gimbal camera is 640 × 360 with a 115° field of view, a pedestrian
      10 m away is about 45 px tall, and at the usual 416 × 416 YOLOv4-tiny finds nothing (score 0.95 at
      960 × 544; one image takes about 130 ms on the CPU of the test machine, 30 ms on its GTX 1050 Ti).
    - The gimbal joints are commanded directly instead of MAVROS mount control. The cgo3 camera joint turns about
      −y, so "60° down" is the joint angle −1.05 rad (its lower limit).
    - In the converted `outdoor1` the pedestrian and the terrain needed fixes in the world converter: the
      `walk.dae` skin is found in the Classic media, its waypoints go up 1 m (the mesh origin is at the hips), and
      the `city_terrain` heightmap is drawn at the heights of Classic. Before that the terrain lay over the
      roads and the pedestrian.
    - Training on a custom data set (the second part of the ROS 1 chapter) is the Darknet procedure of the
      original manual; the `.cfg`/`.weights` it produces load with `--cfg`/`--weights`.

## YOLO on an NVIDIA GPU (optional)

The OpenCV of Ubuntu has no CUDA support, so the GPU path runs the same `.cfg`/`.weights` with PyTorch
(`xtdrone_py/yolo_torch.py`; tiny networks only, anything else falls back to the CPU). Install a CUDA PyTorch
(about 6 GB on disk, needs a working `nvidia-smi`, also under WSL 2):

```bash
scripts/install_yolo_gpu.sh
```

Run it **without `sudo`**: `sudo` drops `/usr/lib/wsl/lib`, where WSL 2 keeps `nvidia-smi`, from `PATH` (the
script refuses to run as root). It installs into `~/.cache/xtdrone/gpu`, apart from other Python packages.
Restart `yolo_detection` afterwards; its start-up line ends with `running on <GPU name>`:

```bash
pkill -f yolo_detection    # or Ctrl-C if it runs in the foreground
ros2 run xtdrone_py yolo_detection typhoon_h480 0 &
```

Delete `~/.cache/xtdrone/gpu` to go back to the CPU. Check that the GPU path gives OpenCV's results
(after `source scripts/xtdrone_env.sh`): `python3 scripts/tests/yolo_gpu_test.py`.

## Visualise

```bash
ros2 run rqt_image_view rqt_image_view /typhoon_h480_0/detections/image   # camera image with the boxes
ros2 topic echo /typhoon_h480_0/detections --once                        # boxes, classes and scores
ros2 topic echo /xtdrone/typhoon_h480_0/cam_pose --once                  # camera orientation (gimbal + body)
```

No boxes on the image means no detection (the person is out of view or too small): lower `--pitch` or fly closer.
