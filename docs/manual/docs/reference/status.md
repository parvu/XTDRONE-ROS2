# Chapter status

Legend: **Tested** = ported, and the test case in `scripts/tests/run_chapter_tests.sh` passed on Ubuntu 24.04 /
ROS 2 Jazzy / Gazebo Harmonic 8.15 / PX4 v1.16.2 / MAVROS 2.16 (6-core CPU, no GPU), last full run 2026-10-12. **Ported** = converted, not (yet) covered by a passing test.
**Partial** = part of the chapter works. **Planned** = waiting for a later migration phase.

| # | Chapter | Status | Test case | Phase |
|---|---|---|---|---|
| 1 | Video introduction | No porting needed | — | — |
| 2–3 | Basic configuration | **Tested** | `ch03` | 1 |
| 4 | Docker | Ported (image not built on the test host) | — | 1 |
| 5 | Single-direction position hold | **Tested** | `ch05` | 1 |
| 6 | PX4 EKF configuration | **Tested** | `ch06` | 1 |
| 7 | Attitude control | **Tested** (both modes) | `ch07` | 1 |
| 8 | Different UAV types | **Tested** (iris, plane, standard_vtol, rover; typhoon_h480, tailsitter, tiltrotor take off in the PX4-level check) | `ch08plane`, `ch08vtol`, `ch08rover` | 1 |
| 9 | Multi-vehicle | **Tested** (6 iris) | `ch09` | 1 |
| 10 | Add a vehicle at runtime | **Tested** | `ch10` | 1 |
| 11 | UGV (CAT Vehicle) | **Tested** (2 UGVs drive and steer; lidars and cameras publish) | `ch11` | 4 |
| 12 | Sensor configuration | **Tested** | `ch12` | 2 |
| 13 | Visual SLAM | **Tested** (ORB-SLAM3 stereo in `outdoor1`: 2 m square on the SLAM pose, ≤ 0.2 m from ground truth) | `ch13` | 5 |
| 14 | VIO | **Tested** (VINS-Fusion stereo + IMU in `outdoor1`: 2 m square on the VIO pose, ≤ 0.6 m from ground truth) | `ch14` | 5 |
| 15 | Ground-truth pose | **Tested** | `ch15` | 1 |
| 16 | Dense reconstruction | **Tested** with ground-truth odometry (RTAB-Map cloud map; VINS odometry waits for chapter 14) | `ch16` | 4 |
| 17 | 2D laser SLAM (Hector → slam_toolbox) | **Tested** (1 m square on the SLAM pose only, ≤ 0.2 m) | `ch17` | 4 |
| 18 | 2D laser SLAM (Cartographer) | **Tested** (1 m square on the SLAM pose only, ≤ 0.1 m) | `ch18` | 4 |
| 19 | 3D laser SLAM | **Tested** (KISS-ICP in `outdoor1`: 2 m square on the lidar odometry, ≤ 0.45 m from ground truth) | `ch19` | 5 |
| 20 | 2D motion planning (move_base → Nav2) | **Tested** (3 goals while mapping, ≤ 0.4 m) | `ch20` | 4 |
| 21 | 3D motion planning | **Tested** (EGO-Planner on the RealSense depth image: through four columns in `indoor1`, 11.5 m to within 1 m of the goal) | `ch21` | 5 |
| 22 | Swarm motion planning | **Tested** (EGO-Planner-Swarm: 4 iris through the windows of `ego_swarm_4` to XTDrone's goals) | `ch22` | 5 |
| 23 | Target detection and tracking | **Tested** (YOLOv4-tiny on the typhoon's gimbal camera finds the `outdoor1` pedestrian; the visual servo follows it, about 33–41 m in the test) | `ch23` | 5 |
| 24 | Formation | **Tested** (9 iris, consensus + avoidance: waiting, cube, pyramid, moving leader) | `ch24` | 3 |
| 25 | Formation (ROS 2) | **Tested** (6 iris: waiting, T, triangle, moving leader) | `ch25` | 3 |
| 26 | Formation HIL | Ported (ROS 2 DDS networking instead of a ROS master; no boards to test) | — | 3 |
| 27 | Formation with communication model | **Tested** (20 iris: leader moves 12 m, UAVs 1-12 follow within 0.65 m, isolated UAV 13 holds) | `ch27` | 3 |
| 28 | Precision landing | **Tested** (3 iris land within 2 cm of tags 0-2, OpenCV detector) | `ch28` | 3 |
| 29 | QGC waypoints for many UAVs | **Tested** (3 iris: a different mission each, read back and flown in AUTO.MISSION) | `ch29` | 1 |
| 30 | Self-driving car | **Tested** with the UGV (30 m lane keeping); PX4 rover variant ported | `ch30` | 4 |
| 31 | UGV planning | **Tested** (slam_toolbox map, hybrid A* + pure pursuit: the CAT Vehicle changes lanes in `outdoor1`, 18 m to within 1 m of the goal) | `ch31` | 5 |
| 32 | UAV + USV (VRX) | **Tested** (WAM-V floats and drives, iris flies from the island) | `ch32` | 4 |
| 33 | Aerial robotic arm | **Tested** (MoveIt 2 + gz_ros2_control: the le_arm under the iris takes the cube from the table and the iris flies off with it) | `ch33` | 5 |
| 34 | Fixed-wing affine formation | Not ported (the source is not in the repository; chapter 35's framework is the template) | — | 5 |
| 35 | Fixed-wing formation tracking a UGV | **Tested** (3 standard VTOLs: take-off, transition, triangle formation over the UGV; followers within about 1.5 m of their slots) | `ch35` | 5 |
| 36 | Flat models | **Tested** | `ch36` | 2 |
| 37 | Moving environment models | **Tested** | `ch37` | 2 |
| 38 | Actors | **Tested** (ROS-controlled actors walk to commanded points) | `ch38` | 4 |
| 39 | Building scenes | Ported (converter workflow, tested on all XTDrone worlds) | `worlds` | 2 |
| 40 | Large scenes | Ported (heightmap worlds `outdoor1`, `robocup` load) | `worlds` | 2 |
| 41 | Wind | **Tested** | `ch41` | 2 |
| 42 | XTDGroundControl | **Tested** (2 iris flown from the GUI, offscreen) | `ch42` | 3 |
| 43 | Acceleration, large swarms | **Tested** | `ch43` | 2 |
| 44 | Contact detection | **Tested** | `ch44` | 2 |
| 45–48 | Theory | Rewritten | — | — |
| — | All XTDrone worlds load (20 converted + `empty`, `empty_zero_g`) | **Tested** | `worlds` | 2 |

Run all tests with `scripts/tests/run_chapter_tests.sh` (chapter [Testing](testing.md)).
