# UR10 Project: Architecture and Handover Guide

State of the project as of **2026-12-22**, branch `main`.

This guide is written **from the point of view of the Jetson**, which is the computer of this system: the robot driver, the gripper, the cameras, the vision nodes and the MuJoCo operator programs all run on it. A second computer (the previous owner used a MacBook) is only needed for [remote operation](#10-install-build-test) or for hand-gesture control.

It is meant to be enough for someone who has never seen the project to run it, understand it and extend it. Older documents in this repository are in Korean; [section 16](#16-other-documents-and-what-is-outdated) says which parts of them are still valid.

**Checked on the Jetson on 2026-12-22:** installed versions, network, connected devices, the running nodes and topics, `./run_mujoco.sh monitor` (the box and the mouse were detected live), a clean build of the three ROS packages in a temporary folder, and all tests (67 ROS tests, 56 operator-program tests, 5 hand-tracking tests). The robot was switched off, so **no motion was executed**. Results "on the real robot" are taken from earlier project notes.

## Contents

1. [What the system does](#1-what-the-system-does)
2. [Safety first](#2-safety-first)
3. [Hardware and network](#3-hardware-and-network)
4. [Architecture](#4-architecture)
5. [Software stack: programs, drivers, libraries](#5-software-stack-programs-drivers-libraries)
6. [Repository map and what is on the Jetson](#6-repository-map-and-what-is-on-the-jetson)
7. [ROS 2 reference](#7-ros-2-reference)
8. [Non-ROS protocols](#8-non-ros-protocols)
9. [Code walkthrough](#9-code-walkthrough)
10. [Install, build, test](#10-install-build-test)
11. [Daily operation](#11-daily-operation)
12. [Configuration](#12-configuration)
13. [Calibration](#13-calibration)
14. [How to extend the project](#14-how-to-extend-the-project)
15. [Known problems, traps and open work](#15-known-problems-traps-and-open-work)
16. [Other documents and what is outdated](#16-other-documents-and-what-is-outdated)
17. [Handover checklist](#17-handover-checklist)

---

## 1. What the system does

A UR10 CB3 arm with an OnRobot RG2 gripper is operated from a Jetson. A MuJoCo window shows the real robot and a translucent "target" robot. Nothing moves until the operator presses **Enter**. Cameras connected to the Jetson find objects on the table, and the robot can be sent to them.

All commands are run in `~/ur10_example` on the Jetson.

| Feature | Command | State |
|---|---|---|
| Print robot state and detections (sends nothing) | `./run_mujoco.sh monitor` | Run on the Jetson 2026-12-22 |
| Show the real robot live (read only) | `./run_mujoco.sh mirror` | Used on the real robot * |
| Move by joint sliders or by dragging an IK ball | `./run_mujoco.sh control` | Used on the real robot * |
| Sine-wave demo around the current pose | `./run_mujoco.sh control --demo` | Used on the real robot * |
| Pick-and-place demo | `./run_mujoco.sh control --pick` | Motion used on the real robot without a gripper. With the RG2 closing on an object: not recorded as tested |
| Go above a detected object | `./run_mujoco.sh control --vision` | Vision pipeline tested on the real cameras |
| Put the mouse upright into the box | `./run_mujoco.sh control --into-box` | Confirmed working with one Enter (2026-12-18) * |
| Cameras, detections and robot frames in 3D | `./run_rviz.sh` | Running on the Jetson 2026-12-22 |
| Hand-gesture control of the real robot | `ros/hand/jetson.sh real` + a Mac with a camera | **Never tested on hardware.** Mock only |

\* The real-robot results were obtained with the same C++ programs built and run on the Mac. The native Jetson build was added on 2026-12-21; moving the real robot with it is **not recorded as tested**. Try `mirror` and a small slider move first.

---

## 2. Safety first

- **Enter moves the real robot.** Keep the pendant speed slider at 10-20 % for anything new and keep the e-stop in reach.
- **Space stops.** It is a software stop and needs the MuJoCo window to have the keyboard. If the screen shows `STOP NOT CONFIRMED`, use the e-stop.
- **A trajectory already sent keeps running** if the program that sent it exits or, in remote operation, if Wi-Fi drops.
- The speed limit in `.env` (`MAX_JOINT_VEL=2.0`, about 115°/s) is just below the UR10 hardware limit.
- Collision checking knows only the robot itself, the gripper with the wrist camera and its plug, the profile table, the two walls in `models/workspace.xml`, and (in `--into-box` only) the detected objects. It does **not** know people, cables, or anything newly placed.
- While the RG2 is mounted, never use `--no-gripper` and never use the programs in `linux/`. Both ignore 23 cm of tool length. After removing the gripper, `--no-gripper` is required.
- `models/ur10_cb3.xml` contains the factory calibration of **this particular robot**. Do not use it for another UR10.

---

## 3. Hardware and network

### 3.1 The Jetson

| Item | Value (read from the machine on 2026-12-22) |
|---|---|
| Board | NVIDIA Jetson Orin Nano Developer Kit, 6 cores, 8 GB RAM + 2 GB swap, 233 GB NVMe (24 % used) |
| OS | Ubuntu 24.04.5 ARM64, L4T R39.2 (JetPack 7.2.2), kernel `6.8.12-1029-tegra` |
| User / repository | `cmcjetson`, `~/ur10_example` |
| Display | Monitor on DisplayPort (1920×1080), X11 desktop on `DISPLAY=:1`. No automatic login |
| Autostart | None. After a reboot, log in and start the scripts by hand |
| Wi-Fi | Out-of-tree DKMS driver `jetson-iwlwifi/1.0`, built for this kernel |

### 3.2 Devices

| Device | Details |
|---|---|
| Robot | UR10 CB3, URSoftware (PolyScope) 3.15.7 |
| Gripper | OnRobot RG2 v2 (rented unit) with Quick Changer and OnRobot Compute Box |
| Fixed camera 1 | Logitech C920, 1280×720 (about 10 fps with YUYV) |
| Fixed camera 2 | Intel RealSense D435i, 848×480 at 15 fps, RGB and depth, USB 3. Serial 936322070277 |
| Wrist camera | Intel RealSense D435 on the gripper, color 640×480 and depth 480×270 at 15 fps (depth only on USB 3). Serial 832112073135. On a USB 3 port on 2026-12-22 |
| Table | Aluminium profile table, 750 × 800 mm top, 790 mm high |
| Markers | ArUco `DICT_4X4_50`, ids 0-3, 80 mm, on the table top ([print sheet](aruco_markers_A4.pdf)) |

### 3.3 Network

```
                          network switch
          ┌──────────────────────┼───────────────────────┐
  UR10 control box               │               OnRobot Compute Box ── RG2
  192.168.0.100                  │               192.168.1.1
                                 │
                  Jetson wired port enP8p1s0   (nmcli connection "ur10-robot")
                  192.168.0.20/24   robot side
                  192.168.1.2/24    gripper side, same port
                  Jetson Wi-Fi wlP1p1s0        internet and SSH
                                 ┊  optional
                  another computer: SSH, and a tunnel to 127.0.0.1:8765
```

The pendant is on 192.168.0.x and the Compute Box on 192.168.1.x, so the pendant OnRobot URCap cannot reach the gripper. The gripper is driven by the Jetson over Modbus TCP. [RG2.md](RG2.md) describes how to move the box to 192.168.0.30 if the URCap is wanted too.

The `ur10-robot` connection connects automatically and is never used as the default route.

### 3.4 Ports

| Port | Where | Purpose |
|---|---|---|
| 29999/TCP | robot | UR Dashboard server (robot mode, safety mode, `play`) |
| 30002, 30004/TCP | robot | UR primary interface and RTDE (used by the driver) |
| 32001-32004/TCP | Jetson | UR driver: reverse, script sender, trajectory, script command |
| 502/TCP | Compute Box | Modbus TCP for the RG2 (one client only) |
| 8765/TCP | Jetson, loopback | `foxglove_bridge` WebSocket, only for remote viewers |
| 9870/UDP | to `UDP_HOST` | bridge → legacy `linux/` programs: robot state |
| 9871/UDP | Jetson, loopback | legacy `linux/` programs → bridge: commands |
| 9872/UDP | Ubuntu PC | `linux/vision_yolo.py` → `linux/mujoco_control.py` |
| 9876/UDP | Mac, loopback | hand tracker → hand viewer |
| 9877/TCP | Jetson, loopback | hand viewer → `ur_hand_bridge` (tunnelled) |

The UR ports are not the usual 50001-50004 (they clashed with the ephemeral ports of the earlier Docker-on-Mac setup). **The pendant External Control URCap must be set to Host IP `192.168.0.20`, port `32002`.**

### 3.5 Pendant settings

- External Control URCap **1.0.5** (1.0.6 does not install on CB3). Program `/programs/cmc.urp` contains one External Control node.
- Installation tab: EtherNet/IP and PROFINET **disabled**, otherwise the driver cannot claim the speed slider and exits.
- Fixed IP 192.168.0.100 / 255.255.255.0.
- TCP offset zero is assumed by the wrist-camera code. Payload centre of gravity was set to (0, 0, 77) mm.

---

## 4. Architecture

### 4.1 Overview

```mermaid
flowchart LR
  subgraph Jetson["Jetson (ROS 2 Jazzy)"]
    APP["mujoco_control / mirror / monitor"]
    BR["ur_bridge (ur10_bridge)"]
    DRV["ur_robot_driver + ros2_control"]
    CAM["usb_cam, realsense2_camera"]
    VIS["ur10_vision (4 nodes)"]
    CLS["object_classifier (YOLO)"]
    FOX["foxglove_bridge :8765"]
  end
  UR["UR10 CB3"]
  RG["Compute Box + RG2"]
  REM["Another computer (optional)"]

  APP -- "/mujoco/command" --> BR
  BR -- "/mujoco/state" --> APP
  BR -- "FollowJointTrajectory action" --> DRV
  DRV -- "/joint_states" --> BR
  DRV <--> UR
  BR -- "Modbus TCP" --> RG
  CAM --> VIS
  CAM --> CLS
  VIS -- "/objects/status" --> CLS
  CLS -- "/objects/labels" --> VIS
  CLS -- "/objects/labels" --> APP
  VIS -- "/objects/detections, /tf" --> APP
  REM -.->|"WebSocket over SSH"| FOX
```

Design rules that explain most of the code:

- **Three independent process groups.** `run_robot.sh` (driver + bridge), `run_vision.sh` (cameras, vision, classifier, `foxglove_bridge`) and the operator program (`run_mujoco.sh`). Restarting one does not disturb the others.
- **The operator program plans, the bridge checks again.** The program does IK, path planning and collision checks. The bridge independently checks joint limits, speed, start pose and program state before it talks to the controller.
- **One custom command topic instead of exposing ROS controllers.** Programs send JSON on `/mujoco/command`; the bridge is the only component that calls the trajectory action.
- **Two transports, one program.** On the Jetson the programs use ROS 2 directly. Built on a Mac, the same code talks to `foxglove_bridge` over WebSocket.

### 4.2 Motion data flow

1. The driver publishes `/joint_states` (125 Hz). The bridge forwards it as `/mujoco/state` (at most 50 Hz).
2. The program draws the real robot, lets the operator choose a target and checks it in MuJoCo.
3. On Enter it sends `move` (one goal pose), `traj` (timed points plus gripper events) or `grip`. Each command carries the newest bridge time the program has seen (`seen`). The bridge rejects commands older than 1 s, so a stall cannot cause a late motion.
4. The bridge validates and sends a `FollowJointTrajectory` goal to `scaled_joint_trajectory_controller`. Gripper events split the trajectory into legs; the next leg starts only after the gripper has finished.
5. The bridge answers with accept or reject and a reason, shown on screen.

### 4.3 Vision data flow

1. `auto_calibration_node` finds the four table markers in both fixed cameras and publishes `base → camera` transforms on `/tf`.
2. `camera_sync_node` pairs C920 and D435i frames by timestamp and attaches the matching aligned depth (`/camera_sync/rgbd`).
3. `object_localization_node` takes regions at least 10 mm above the table, refines outlines in both images with GrabCut, and publishes position, size and yaw in the robot base frame (`/objects/detections`).
4. `object_classifier` runs YOLO segmentation on crops and on the whole table area of both cameras and publishes names (`/objects/labels`). The localization node uses those names, and object heights known from `object_sizes.yaml`.
5. The classifier also searches the wrist image. When the wrist camera rests above a flat known object, it gives a more exact position, which replaces the fixed-camera position (`views = 3`).
6. The operator program merges detections and labels and keeps a stable number per object (`ObjectMemory`), even while the robot hides it.

### 4.4 Hand teleoperation data flow (separate mode)

```
Mac camera → MediaPipe (Python) ─UDP 9876→ mujoco_hand            (simulation only)
                                 └─UDP 9876→ mujoco_hand_remote ─TCP 9877 (SSH)→ ur_hand_bridge ⇄ guard.py
                                                                     ├→ scaled_joint_trajectory_controller/joint_trajectory
                                                                     └→ RG2 over Modbus
```

`ur_hand_bridge` **replaces** `ur_bridge`; they cannot run at the same time (the hand bridge binds UDP 9871 to enforce this). It is not built by default.

---

## 5. Software stack: programs, drivers, libraries

### 5.1 Drivers, third-party packages and installed versions

| Package | Installed on the Jetson | Role |
|---|---|---|
| `ros-jazzy-desktop` | 0.11.0 | ROS 2 Jazzy, includes RViz2 |
| `ros-jazzy-ur` / `ur_robot_driver` | 3.10.0 (`ur_client_library` 2.17.0) | Official Universal Robots driver with `ros2_control` |
| `usb_cam` | 0.8.1 + fix, commit `c37d78c`, built into `ros2_ws/install` by [build_c920_driver.sh](../ros2_ws/build_c920_driver.sh) | C920. The apt version has a timestamp bug of about 0.9 s |
| `ros-jazzy-realsense2-camera` | 4.59.1 (librealsense 2.59.1) | D435i and wrist D435 |
| `ros-jazzy-foxglove-bridge` | 3.6.3 | WebSocket access for remote viewers |
| `nvidia-jetpack` | 7.2.2 (CUDA for the classifier) | |
| OpenCV | NVIDIA 4.8.0 development files **and** Ubuntu 4.6 runtime libraries | see [traps](#15-known-problems-traps-and-open-work) |
| Toolchain | CMake 3.28.3, Python 3.12.3, Eigen 3.4.0, nlohmann/json 3.11.3 | |
| `.venv-fusion` | torch 2.15.0 (CUDA 13.2), torchvision 0.29.2, ultralytics 8.4.237, numpy 1.26.4 | Classifier and YOLO export |
| External Control URCap | 1.0.5, on the pendant | Runs the driver's program on the robot |
| Gripper driver | own code, [gripper.cpp](../ros2_ws/src/ur10_bridge/src/gripper.cpp) | RG2 over Modbus TCP, no third-party library |

The UR driver is started through [ros/start_driver.sh](../ros/start_driver.sh), not directly. It patches a copy of the official `ur.urdf.xacro` to pass `robot_receive_timeout` (not available as a launch argument) and sets the non-default ports.

### 5.2 Libraries

| Where | Libraries |
|---|---|
| `ur10_bridge` (C++20) | rclcpp, rclcpp_action, control_msgs, nlohmann/json, POSIX sockets. Hand bridge only: Eigen, Boost.Asio, MuJoCo 4.0.1, ur_dashboard_msgs |
| `ur10_vision` (C++17) | rclcpp, OpenCV ≥ 4.6 (ArUco, calib3d), Eigen, yaml-cpp, cv_bridge, image_transport, tf2 |
| `ur10_classifier` (C++20) | LibTorch (from the Python `torch` wheel in `.venv-fusion`), OpenCV, yaml-cpp, nlohmann/json |
| `mac/cpp` (C++20), the operator programs | MuJoCo 4.0.1 (`mujoco-core` wheel in `out/mujoco-jetson/venv`) and its `simulate` viewer source, GLFW, Eigen, Boost (Asio, Beast), nlohmann/json, stb, lodepng, GoogleTest |
| `mac/hand_tracking` (Python 3.12 ARM64) | mediapipe 1.4.0, opencv-contrib-python 5.1.0.95, numpy 2.4.6 |
| Classifier Python (`.venv-fusion`) | [ros/classifier_requirements.txt](../ros/classifier_requirements.txt): numpy<2, opencv-python 4.11, torch 2.15.0, torchvision, ultralytics 8.4.237 |
| `linux/`, `training/`, `tools/` | numpy, opencv-contrib-python, mujoco, ultralytics, scipy, trimesh, pycollada, Pillow (per script) |

CMake downloads `simulate` (from the MuJoCo repository, same tag as the library), `lodepng`, `stb` and `googletest` on the first configure, so the first build needs internet.

### 5.3 Executables

| Executable | Built by | Purpose |
|---|---|---|
| `mujoco_control` | `run_mujoco.sh build` | Main application |
| `mujoco_mirror` | `run_mujoco.sh build` | Read-only mirror, prints flange position (used for calibration) |
| `monitor` | `run_mujoco.sh build` | Prints robot state and detections; sends nothing |
| `ur_bridge` | colcon | Command checking and gripper |
| `ur_hand_bridge` | `ros/hand/jetson.sh build` | Hand teleoperation servo loop (not built by default) |
| `auto_calibration_node`, `camera_sync_node`, `depth_xyz_node`, `object_localization_node` | colcon | Vision |
| `object_classifier` | colcon | YOLO |
| `mujoco_hand`, `mujoco_hand_remote` | Mac build only | Hand teleoperation viewers |

### 5.4 Scripts at the repository root

| Script | What it does |
|---|---|
| `./run_robot.sh [start\|bridge\|stop\|status\|fg]` | UR driver + bridge in the background, logs in `logs/`. `bridge` restarts only the bridge. `USE_MOCK=true` needs no robot |
| `./run_vision.sh [start\|objects\|classifier\|stop\|status]` | Cameras, vision, `foxglove_bridge`, classifier. `objects` keeps cameras and calibration running. Flags: `FOXGLOVE=false`, `WRIST=false`, `WRIST_DEPTH=false` (automatic when the wrist camera is not on USB 3) |
| `./run_mujoco.sh {build\|control\|mirror\|monitor}` | Build and run the operator programs with the native ROS 2 transport |
| `./run_rviz.sh` | RViz2 with [jetson_vision.rviz](../ros2_ws/src/ur10_vision/config/jetson_vision.rviz) |
| `./restart_robot.sh [--play]` | Recovery for `NO DATA` / `FROZEN`: checks the robot, restarts driver and bridge, waits for joint data |

---

## 6. Repository map and what is on the Jetson

### 6.1 Repository

```
ur10_example/
├── .env                        robot/gripper addresses and motion limits
├── run_*.sh, restart_robot.sh  see 5.4
├── docker-compose.yml, docker/ old Mac-direct Docker setup; docker/Dockerfile is also used by the hand mock
├── ros/
│   ├── start_driver.sh         UR driver launcher
│   ├── jetson_cameras.launch.xml   simple camera-only launch (superseded by dual_camera.launch.xml)
│   ├── classifier_requirements.txt
│   └── hand/                   hand teleoperation: jetson.sh, guard.py, mocks, tests, package.sh
├── ros2_ws/
│   ├── README.md               detailed vision documentation (Korean)
│   ├── prepare_jetson_opencv.sh, build_c920_driver.sh
│   └── src/
│       ├── ur10_bridge/        command bridge, gripper driver, hand bridge
│       ├── ur10_vision/        calibration, sync, depth query, object localization, msg/srv, config, launch
│       └── ur10_classifier/    YOLO naming and wrist-camera measurement
├── mac/
│   ├── cpp/                    operator programs, used on the Jetson despite the folder name (include/, src/, apps/, test/)
│   ├── hand_tracking/          Python MediaPipe sender and config.json
│   └── run_hand_teleop.sh
├── linux/                      older Python programs for a single Ubuntu PC
├── models/                     MuJoCo scenes, meshes, calibrations, (untracked) YOLO weights
├── training/                   collect → label → build → train → export for the table-specific YOLO
├── tools/                      marker/board PDFs, table mesh, mesh conversion, object asset download
├── docs/                       documents (this file)
└── out/, logs/                 generated, not in git
```

### 6.2 On the Jetson but not in git

| Path | What it is |
|---|---|
| `ros2_ws/build`, `ros2_ws/install` | ROS build. C++ nodes built 2026-12-18 or earlier; `object_classifier` was rebuilt on 2026-12-22 with the uncommitted wrist-depth work |
| `ros2_ws/build/opencv_abi` | OpenCV 4.6 development files used to build `usb_cam` |
| `.venv-fusion/` | Classifier Python environment |
| `out/mujoco-jetson/` | `build/` (operator programs, rebuilt 2026-12-22) and `venv/` (MuJoCo). `*.old-20261222` folders are the previous source copy and build and can be deleted |
| `~/ur10_handover_private/` | Handover notes that must not go into the public repository |
| `models/yolo/` | `table-seg.pt` + `.torchscript` (mouse and box, in use), `table-seg-mouse.pt`, `yolo11{s,m,l}-seg.pt` |
| `out/dataset/` | Training pictures and labels (52 MB) |
| `~/.ros/ur10_vision/` | Camera calibration history |
| `logs/` | Logs of the run scripts |
| `~/ur10_backup_python`, `~/ur10_bridge_backup`, `~/ur10-hand-fe83ad9` | Leftover backups and a hand-control test copy |

The Jetson also has local branches that are not the working branch. Its branch `jetson` (2 commits of 2026-12-18) is not on GitHub; a file comparison shows `main` has the same or newer version of its code (the only extra is one `camera_info_url` line in the superseded camera-only launch file). One `git stash` holds older vision work in progress and was not compared.

---

## 7. ROS 2 reference

`run_robot.sh`, `run_mujoco.sh` and `run_rviz.sh` set `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. `run_vision.sh` does not set it. The hand stack uses `ROS_DOMAIN_ID=74`; everything else uses the default domain.

The node and topic names below match the live graph on the Jetson (2026-12-22). Source the workspace before using the CLI:

```bash
source /opt/ros/jazzy/setup.bash && source ~/ur10_example/ros2_ws/install/setup.bash
```

### 7.1 Nodes

| Node | Executable / package | Started by |
|---|---|---|
| UR driver nodes (`controller_manager`, controllers, `robot_state_publisher`, dashboard client ...) | `ur_robot_driver/ur_control.launch.py` | `run_robot.sh` |
| `ur_udp_bridge` | `ur10_bridge/ur_bridge` | `run_robot.sh` |
| `/webcam/usb_cam` | `usb_cam/usb_cam_node_exe` | `run_vision.sh` |
| `/camera/camera` | `realsense2_camera` | `run_vision.sh` |
| `/wrist/d435` | `realsense2_camera` | `run_vision.sh`, 15 s later |
| `foxglove_bridge` | `foxglove_bridge` | `run_vision.sh` |
| `auto_calibration_node` | `ur10_vision` | `run_vision.sh` |
| `camera_sync_node` | `ur10_vision` | `run_vision.sh` |
| `depth_xyz_node` | `ur10_vision` | `run_vision.sh` |
| `object_localization_node` | `ur10_vision` | `run_vision.sh` |
| `object_classifier` | `ur10_classifier` | `run_vision.sh` |
| `ur_hand_bridge` | `ur10_bridge` (`-DBUILD_HAND_BRIDGE=ON`) | `ros/hand/jetson.sh mock\|real` |
| `hand_guard` | [ros/hand/guard.py](../ros/hand/guard.py) | same |
| `mujoco_robot_<pid>`, `mujoco_objects_<pid>` | the operator programs | `run_mujoco.sh` |
| `controller_stopper`, `ur_robot_state_helper`, `trajectory_until_node` | `ur_robot_driver` | `run_robot.sh` |
| `rviz` | RViz2 | `run_rviz.sh` |

### 7.2 Topics: robot control

| Topic | Type | Publisher → Subscriber | Notes |
|---|---|---|---|
| `/mujoco/command` | `std_msgs/String` (JSON) | operator program → `ur_bridge` | [format](#81-mujococommand) |
| `/mujoco/state` | `std_msgs/String` (JSON) | `ur_bridge` → operator program | [format](#82-mujocostate) |
| `/joint_states` | `sensor_msgs/JointState` | driver → `ur_bridge` | 125 Hz |
| `/io_and_status_controller/robot_program_running` | `std_msgs/Bool` | driver → `ur_bridge`, `ur_hand_bridge` | reliable, transient local |
| `/io_and_status_controller/robot_mode` | `ur_dashboard_msgs/RobotMode` | driver → `ur_hand_bridge` | |
| `/io_and_status_controller/safety_mode` | `ur_dashboard_msgs/SafetyMode` | driver → `ur_hand_bridge` | |
| `/robot_description` | `std_msgs/String` | driver → `ur_hand_bridge`, `hand_guard` | used to tell mock from real |
| `/scaled_joint_trajectory_controller/controller_state` | `control_msgs/JointTrajectoryControllerState` | driver → `ur_hand_bridge` | |
| `/scaled_joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | `ur_hand_bridge` → driver | one point, 60 ms, at 50 Hz |
| `/tcp_pose_broadcaster/pose` | `geometry_msgs/PoseStamped` | driver → `object_classifier` | calibrated flange pose in `base` |
| `/hand/heartbeat` | `std_msgs/Int64` | `ur_hand_bridge` → `hand_guard` | monotonic ns, sign = streaming |
| `/hand/permit` | `std_msgs/Int64` | `hand_guard` → `ur_hand_bridge` | monotonic ns, negative = not permitted |

### 7.3 Topics: cameras (from the drivers)

| Topic | Type |
|---|---|
| `/webcam/image_raw`, `/webcam/camera_info` | `sensor_msgs/Image`, `CameraInfo` |
| `/camera/camera/color/image_raw`, `.../camera_info` | same |
| `/camera/camera/aligned_depth_to_color/image_raw`, `.../camera_info` | `16UC1`, 1 unit = 1 mm |
| `/wrist/d435/color/image_raw`, `.../camera_info` | same |
| `/wrist/d435/aligned_depth_to_color/image_raw` | same (mm) |

Every image topic also has `/compressed` variants from `image_transport`.

### 7.4 Topics: vision

| Topic | Type | From → To |
|---|---|---|
| `/calibration/status` | `String` (YAML) | calibration → depth, objects |
| `/calibration/valid` | `Bool` heartbeat | calibration |
| `/calibration/{c920,d435i}/valid` | `Bool` heartbeat | calibration → classifier |
| `/calibration/{c920,d435i}/reprojection_error` | `Float64` (RMS px) | calibration |
| `/calibration/{c920,d435i}/debug_image` | image | calibration |
| `/calibration/markers` | `visualization_msgs/MarkerArray` | calibration |
| `/camera_sync/pair` | `ur10_vision/CameraPair` | sync (on demand) |
| `/camera_sync/rgbd` | `ur10_vision/SyncedRgbd` | sync → depth, objects |
| `/camera_sync/skew_ms`, `/camera_sync/status` | `Float64`, `String` | sync |
| `/camera_sync/preview`, `/camera_sync/rgbd_preview` | image | sync |
| `/vision/base_xyz` | `geometry_msgs/PointStamped` | depth node |
| `/vision/xyz_status` | `String` | depth node |
| `/vision/xyz_preview` | image | depth node |
| `/objects/detections` | `ur10_vision/TabletopObjects` | objects → operator program |
| `/objects/status` | `String` (YAML) | objects → classifier |
| `/objects/labels` | `String` (JSON) | classifier → objects, operator program |
| `/objects/markers` | `MarkerArray` | objects |
| `/objects/preview` | image | objects |
| `/wrist/objects/labels` | `String` (JSON) | classifier → objects |
| `/wrist/objects/preview/compressed` | `sensor_msgs/CompressedImage` | classifier |
| `/tf` | `tf2_msgs/TFMessage` | calibration → objects, classifier, depth, operator program |

The exact JSON fields of the two label topics are documented at the top of [object_classifier_node.cpp](../ros2_ws/src/ur10_classifier/src/object_classifier_node.cpp).

### 7.5 Services

| Service | Type | Server | Purpose |
|---|---|---|---|
| `/mujoco/start_program` | `std_srvs/Trigger` | `ur_bridge` | Start the pendant program via Dashboard `play` |
| `/calibration/recalibrate` | `std_srvs/Trigger` | calibration | Clear samples and calibrate again |
| `/vision/pixel_to_base` | `ur10_vision/PixelToBase` | depth node | D435i pixel → XYZ in `base` |
| `/hand/stop`, `/hand/reset` | `std_srvs/Trigger` | `ur_hand_bridge` | Latch / release the software stop |
| `/hand/trip` | `std_srvs/Trigger` | `hand_guard` | Latch and deactivate the trajectory controller |
| `/controller_manager/list_controllers`, `/switch_controller` | `controller_manager_msgs` | driver | used by `hand_guard` |

```bash
ros2 service call /calibration/recalibrate std_srvs/srv/Trigger '{}'
ros2 service call /vision/pixel_to_base ur10_vision/srv/PixelToBase "{u: 424, v: 240}"
```

### 7.6 Actions

| Action | Type | Server | Client |
|---|---|---|---|
| `/scaled_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | UR driver | `ur_bridge` only |

The project defines no actions of its own. The graph also shows `/trajectory_until_node/execute` (UR driver) and `triggered_calibration` (RealSense), which the project does not use.

### 7.7 Custom interfaces (`ur10_vision`)

```
TabletopObject.msg   uint32 id, geometry_msgs/Pose pose, geometry_msgs/Vector3 size, float64 yaw_deg,
                     float64 height_m, top_z_m, table_z_m, uint8 views, float64 view_gap_mm, uint32 observations
TabletopObjects.msg  std_msgs/Header header, TabletopObject[] objects
CameraPair.msg       sensor_msgs/Image c920, d435i, int64 d435i_minus_c920_ns
SyncedRgbd.msg       CameraPair rgb, sensor_msgs/Image aligned_depth
PixelToBase.srv      int32 u, v, int64 stamp_ns  →  bool success, string reason,
                     PointStamped optical, base, uint32 samples
```

`views`: 1 = one camera, 2 = both fixed cameras, 3 = refined by the wrist camera.

> **The WebSocket transport decodes `TabletopObjects` by hand** (field by field, in order) in `parseDetections` in [object_stream.cpp](../mac/cpp/src/object_stream.cpp). If you change either `.msg` file, change that function and its test too, or a remote Mac build reads garbage without a compile error. Check `ros_transport.cpp` (used on the Jetson) as well.

### 7.8 TF frames

```
base_link ── base (UR controller frame: same origin, rotated π about z; from the UR driver)
  └ ... ─ tool0
base ─┬ c920_optical_frame                                  (auto_calibration_node)
      └ camera_link ─ camera_color_optical_frame            (first: calibration, rest: RealSense driver)
```

**All project coordinates are in `base`** (what the pendant calls Base), in metres and radians. The MuJoCo world frame is the same, with the table top near z = 0. The real table surface is 5-8 mm below z = 0.

### 7.9 Parameters and launch files

| Node | Parameter file | Main parameters |
|---|---|---|
| calibration | `calibration.yaml`, `table_markers.yaml` | `config`, `table`, `output_dir` |
| sync | `sync.yaml` | `max_skew_ms`, `max_age_ms`, `queue_size`, `reliable_inputs`, `preview_hz` |
| depth | `depth.yaml` | `pixel`, `depth_scale_m`, `radius`, `table_bias.*` |
| objects | `objects.yaml`, `object_sizes.yaml` | height/size limits, `confirm_frames`, `still_m`, `smoothing`, `use_c920` |
| classifier | command line | `model`, `device`, `wrist_confidence`, `wrist_camera_drop_m`, `wrist_finger_px`, topic names (`wrist_image`, `wrist_depth`, `wrist_info`) |

All files are in [ros2_ws/src/ur10_vision/config](../ros2_ws/src/ur10_vision/config). They are installed by `colcon build`, so rebuild after editing (or pass another path as an argument).

| Launch file | Starts |
|---|---|
| `dual_camera.launch.xml` | `foxglove_bridge`, both fixed cameras, `auto_calibration.launch.xml`, wrist camera after 15 s |
| `auto_calibration.launch.xml` | calibration + optionally sync, depth, objects (`start_sync`, `start_xyz`, `start_objects`) |
| `camera_sync.launch.xml`, `depth_xyz.launch.xml`, `object_localization.launch.xml` | one node each |
| `wrist_camera.launch.xml` | wrist D435 (use `wrist_depth:=false` on USB 2) |

`dual_camera.launch.xml` gives `foxglove_bridge` a topic whitelist that hides raw images, `/camera_sync/pair` and `/camera_sync/rgbd`, because they saturated the Wi-Fi. A new topic that is invisible to a remote viewer may be excluded by this regular expression.

---

## 8. Non-ROS protocols

### 8.1 `/mujoco/command`

```json
{"cmd": "move", "q": [6 joint angles, rad], "id": 1, "seen": 1797000000.1}
{"cmd": "traj", "dt": 0.4, "points": [[6], [6]], "grips": [{"index": 12, "width": 0.05, "force": 20}], "id": 2, "seen": 0}
{"cmd": "grip", "width": 0.06, "force": 20, "id": 3, "seen": 0}
{"cmd": "stop", "id": 4}
```

Joint order: `shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3`.

Checks in [checks.cpp](../ros2_ws/src/ur10_bridge/src/checks.cpp): joint range ±2π (elbow ±π); `dt` 0.02-0.5 s; 2-1500 points; at most 360 s; peak speed ≤ 1.05 × `MAX_JOINT_VEL`; ends at rest; starts within 1° of the current pose; robot rests while the gripper moves; width 0-110 mm; force 3-40 N. Additionally: fresh and not frozen joint data, pendant program running, no other motion running, command not older than 1 s (`stop` is exempt).

### 8.2 `/mujoco/state`

```json
{"t": 0.0, "q": [6], "grip": 0.075, "now": 1797000000.1}
{"status": {"program_running": true, "goal": "executing", "msg": "...", "require_program": true,
            "frozen": false, "max_joint_vel": 2.0, "last_id": 2,
            "reply": {"id": 2, "accepted": true, "reason": "..."},
            "gripper": {"connected": true, "busy": false, "detected": false, "width": 0.075, "problem": ""}},
 "now": 1797000000.2}
```

`goal` is one of `idle, accepted, executing, succeeded, canceled, aborted, rejected, unknown`. `frozen` means joint values have not changed for 2 s (brakes on, or the driver lost RTDE).

The program side of this protocol is [robot_link.cpp](../mac/cpp/src/robot_link.cpp). **It and the bridge must be the same version.**

### 8.3 UDP (legacy `linux/` programs)

The same JSON as above, without `now`: state to `UDP_HOST:9870`, commands on port 9871. UDP commands skip the age check, so the port is bound to loopback.

### 8.4 Foxglove WebSocket (remote operation only)

A program built without ROS (on a Mac) has its own small client ([foxglove.cpp](../mac/cpp/src/foxglove.cpp), subprotocol `foxglove.sdk.v1`) and a minimal CDR reader ([cdr.hpp](../mac/cpp/include/cdr.hpp)). It advertises `/mujoco/command`, subscribes to state, detections, labels and `/tf`, and calls `/mujoco/start_program`.

`foxglove_bridge` listens on loopback only, but anyone who can reach that port (including through the SSH tunnel) can publish motion commands.

### 8.5 RG2 Modbus TCP (unit id 65)

| Register | Meaning |
|---|---|
| 0 | force, 0.1 N |
| 1 | width, 0.1 mm |
| 2 | command: 16 = grip (with fingertip offset), 8 = stop |
| 268 | status bits: 0 busy, 1 object detected, 2-6 safety switches |
| 275 | current width with offset, 0.1 mm |
| 1536 | product code, `0x20` = RG2 |

A tripped safety switch is cleared by power cycling the tool: write 2 to register 0 of Modbus **unit 63** (or use the Compute Box web page). The object may fall.

### 8.6 Hand teleoperation

- Tracker → viewer (UDP 9876), one JSON per frame: `{"version":1,"seq","timestamp","track","tracking","confidence","hand":{"x","y","palm_scale","roll","pinch_ratio"}}`.
- Viewer → hand bridge (TCP 9877), newline JSON: `op` (`arm`, `follow`, `stop`, `halt`), `epoch`, `mock`, `tick`, `age`, `seq`, `track`, `grip`, `x`, `y`, `pinch`.
- Bridge → viewer: `tick, mock, epoch, active, ready, locked, reason, width, ik, q, goal`.

Details: [HAND_TELEOP.md](HAND_TELEOP.md), [HAND_JETSON.md](HAND_JETSON.md).

---

## 9. Code walkthrough

### 9.1 `ur10_bridge`

| File | Contents |
|---|---|
| `src/main.cpp`, `src/bridge.cpp`, `src/bridge.hpp` | The `ur_bridge` node: topics, command handling, action client, gripper sequencing, slip detection (stops if the fingers close 4 mm further while carrying) |
| `src/checks.cpp` | Pure validation of targets, trajectories and grips |
| `src/gripper.cpp` | RG2 driver thread (Modbus, 50 ms poll) and a simulated gripper for mock mode (virtual 40 mm object) |
| `src/network.cpp` | Sockets, hostname resolution, Dashboard `play` |
| `src/hand_bridge.cpp` | 2D hand servo loop with IK, expiry and latching stop. Compiles sources from `mac/cpp` |
| `test/` | `test_checks`, `test_gripper` |

### 9.2 `ur10_vision`

| File | Contents |
|---|---|
| `src/auto_calibration_node.cpp` | Node: marker calibration, TF, validity, restore after restart |
| `src/detector.cpp`, `calibration.cpp`, `tracker.cpp`, `report.cpp` | ArUco detection, PnP, sample state machine (`WAITING_FOR_CAMERA` → `COLLECTING_SAMPLES` → `CALIBRATED` ...), YAML reports |
| `src/camera_sync_node.cpp`, `include/ur10_vision/pairer.hpp` | Timestamp pairing |
| `src/depth_xyz_node.cpp`, `depth.cpp`, `depth_bias.cpp` | Pixel → 3D, table-depth bias correction |
| `src/object_localization_node.cpp`, `objects.cpp` | Height segmentation, GrabCut outlines, fitting, tracking, known sizes, wrist refinement |
| `test/` | `test_calibration`, `test_depth`, `test_objects`, `test_pairer`, `check_depth_bias` (offline tool) |

### 9.3 `ur10_classifier`

| File | Contents |
|---|---|
| `src/object_classifier_node.cpp` | Node: crops, table search, wrist search |
| `src/detector.cpp` | TorchScript YOLO segmentation on GPU with LibTorch, pre/post-processing |
| `src/labels.cpp` | Names smoothed over several looks |
| `src/table_search.cpp` | Objects found per camera and tracked over time |
| `src/camera.cpp` | Projection, ray-plane intersection, footprint and known-box fitting |
| `src/wrist_depth.cpp` | Table plane, height and size of an object from the wrist depth picture |
| `src/status.cpp` | Parses `/objects/status` |

### 9.4 `mac/cpp` (the operator programs)

Despite the folder name this is what runs on the Jetson. Static library `ur10` plus small `apps/`. Namespace `ur10`.

| File (`src/` + `include/`) | Contents |
|---|---|
| `control_options` | Command line of `mujoco_control` |
| `control_app` | Main loop: read robot and objects, preview, keys, send, on-screen panels |
| `controller` | MuJoCo scene, damped least-squares IK, collision filtering and path checks. No window or network, so it is unit-testable |
| `arm_ik` | Analytic UR10 IK (up to 8 solutions) used as seeds |
| `pick_plan` | `--pick` and `--vision` trajectories, straight vertical moves, several route options |
| `into_box` | `--into-box`: look with the wrist camera, grip, turn upright, lower into the box |
| `gripper_model` | Attaches `rg2.xml` to a robot, finger kinematics |
| `robot_link` | Command/state protocol, stop resending, replies |
| `object_stream` | Receives detections, labels, camera positions |
| `object_memory` | Stable object numbers, hidden and removed objects |
| `foxglove`, `cdr.hpp` | WebSocket client and message decoding (remote builds) |
| `ros_transport` | Native ROS 2 transport, the default on the Jetson (`-DUR10_ROS2=ON`) |
| `viewer`, `text_panel` | MuJoCo window and text overlays |
| `hand_receiver`, `hand_control`, `hand_channel.hpp` | Hand teleoperation |
| `test/` | `test_objects`, `test_motion`, `test_robot_link`, `test_hand_control` |

Threads: macOS requires drawing on the main thread, so `Viewer::run` draws there and runs the program on a second thread. Hold `viewer.lock()` while changing the MuJoCo model or data. Network receivers have their own threads and hand data over through mutex-protected queues.

Collision filtering is set in `Controller::filterCollisions`: only the collision geoms (group 3) of the **target** robot collide, with itself and with obstacles.

### 9.5 `mac/hand_tracking`

`hand_tracker.py` (camera and MediaPipe), `gesture.py` (palm centre and pinch ratio, keeps one hand), `filters.py` (EMA smoothing), `mock_hand.py` (synthetic hand), `config.json` (ports, workspace, speeds).

### 9.6 `linux/` (legacy)

`mujoco_control.py`, `mujoco_mirror.py`, `pick_demo.py`, `vision_yolo.py` (webcam-only object poses), `vision_aruco.py`, `calibrate_camera.py`, `calibrate_extrinsic.py`. They talk to the bridge over UDP. No gripper support. Kept mainly for lens calibration.

### 9.7 `models/`

| File | Contents |
|---|---|
| `ur10_cb3.xml` | UR10 with official meshes and this robot's factory calibration |
| `ur10_calibration.yaml` | The extracted calibration (`ur_calibration`) |
| `rg2.xml` | RG2, attached at `tool0` at run time |
| `ur10_control_scene.xml` | `real_` and `target_` robots, IK marker, demo objects |
| `ur10_table_scene.xml` | Mirror scene |
| `workspace.xml` | Obstacles (two walls). **Add new fixed obstacles here** |
| `profile_table.xml` | Generated by `tools/make_profile_table.py`; do not edit |
| `camera_c920.yaml` | C920 intrinsics used by ROS |
| `camera_c920.json`, `camera_extrinsic.json` | Calibrations used only by `linux/` |
| `assets/` | Meshes (licences inside), wall texture, object models |
| `yolo/` | Weights, **not in git** |

`mac/cpp` and the hand bridge read `models/` from a path compiled in at build time; rebuild if you move the repository.

---

## 10. Install, build, test

### 10.1 Rebuild after a change

```bash
cd ~/ur10_example && git pull

# operator programs (mac/cpp)
./run_mujoco.sh build

# ROS packages
cd ros2_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
export OPENCV46=$PWD/build/opencv_abi/usr/lib/aarch64-linux-gnu/cmake/opencv4   # in ros2_ws; see the OpenCV trap
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --packages-select <package> \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DOpenCV_DIR=$OPENCV46
cd .. && ./run_robot.sh bridge     # or ./run_vision.sh objects | classifier
```

The `OpenCV_DIR` flag matters: see the [OpenCV trap](#15-known-problems-traps-and-open-work). `build/opencv_abi` is deleted together with `build/`; recreate it with `bash prepare_jetson_opencv.sh`. There is no CI or deploy script.

`run_mujoco.sh build` needs internet on its first run (it downloads MuJoCo sources and helpers). It builds from `out/mujoco-jetson/source/mac/cpp` **instead of** `mac/cpp` if that folder exists. An old copy there was renamed to `out/mujoco-jetson/source.old-20261222` on 2026-12-22; keep the `source` folder absent.

### 10.2 Tests

```bash
# ROS packages
cd ~/ur10_example/ros2_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
colcon test --packages-select ur10_vision ur10_bridge ur10_classifier && colcon test-result --verbose

# operator programs: run_mujoco.sh builds without tests, so use a separate build folder
cd ~/ur10_example
cmake -S mac/cpp -B out/mujoco-test -DUR10_ROS2=ON -DBUILD_TESTING=ON \
    -DMUJOCO_DIR=$PWD/out/mujoco-jetson/venv/lib/python3.12/site-packages/mujoco
cmake --build out/mujoco-test --parallel 2 && ctest --test-dir out/mujoco-test --output-on-failure
```

On 2026-12-22 all of these passed on the Jetson: 67 ROS tests, 56/56 operator-program tests, and `python3 -m unittest discover -s mac/hand_tracking` (5 tests). A clean build of the three packages takes 10-16 minutes with the camera stack running. Most C++ nodes installed in `ros2_ws/install` date from 2026-12-18 or earlier and there are later commits under `ros2_ws/src`; whether they differ in behaviour was not checked, so rebuild once before relying on a recent change.

### 10.3 Mock testing

| What | How |
|---|---|
| Robot + bridge without a robot | `USE_MOCK=true ./run_robot.sh fg` (gripper is simulated too if `GRIPPER_IP` is set) |
| Operator window without a robot | `./run_mujoco.sh mirror --demo` |
| Hand bridge and guard | `ros/hand/jetson.sh build`, then `driver-mock` and `mock` in two terminals (see [HAND_JETSON.md](HAND_JETSON.md)) |

### 10.4 Setting up a new Jetson

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ur ros-jazzy-realsense2-camera ros-jazzy-usb-cam \
    ros-jazzy-foxglove-bridge build-essential cmake git nlohmann-json3-dev libeigen3-dev libyaml-cpp-dev \
    libboost-dev libglfw3-dev python3-venv libavcodec-dev libavutil-dev libswscale-dev

git clone https://github.com/perman0519/ur10_example.git ~/ur10_example   # must be at this path
cd ~/ur10_example
python3 -m venv --system-site-packages .venv-fusion
.venv-fusion/bin/pip install -r ros/classifier_requirements.txt
# copy models/yolo/table-seg.pt and yolo11s-seg.pt here (not in git)

cd ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y    # everything listed in package.xml
bash prepare_jetson_opencv.sh      # only for the NVIDIA OpenCV 4.8 / Ubuntu 4.6 mix
bash build_c920_driver.sh
export OPENCV46=$PWD/build/opencv_abi/usr/lib/aarch64-linux-gnu/cmake/opencv4
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --packages-select ur10_bridge ur10_vision ur10_classifier \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DOpenCV_DIR=$OPENCV46
cd .. && ./run_mujoco.sh build
```

Then create the wired connection `ur10-robot` with both addresses of [section 3.3](#3-hardware-and-network). Create `.venv-fusion` **before** `colcon build`: without torch the classifier is skipped with only a warning. The classifier exports `.pt` to `.torchscript` on start; this must happen on the machine that runs it.

These steps are assembled from the scripts and documents. They have not been tried on a clean Jetson.

### 10.5 Optional: operating from a Mac

```bash
brew install cmake boost eigen glfw nlohmann-json
pip install mujoco==4.0.1
cmake -S mac/cpp -B mac/cpp/build && cmake --build mac/cpp/build -j8
ctest --test-dir mac/cpp/build

ssh -N -L 127.0.0.1:8765:127.0.0.1:8765 cmcjetson@<jetson-address>   # keep running
mac/cpp/build/mujoco_control --vision
```

The Mac link needs `run_vision.sh` on the Jetson (it starts `foxglove_bridge`) and not `FOXGLOVE=false`.

---

## 11. Daily operation

1. Power the robot; on the pendant **ON → START** (release brakes). Power the Compute Box.
2. On the Jetson desktop, in a terminal:
   ```bash
   cd ~/ur10_example
   FOXGLOVE=false ./run_vision.sh   # keep the arm away from the four table markers while it starts
   ./run_robot.sh
   ```
   Leave out `FOXGLOVE=false` if a remote computer should connect.
3. Press Play on the pendant program (or let the first Enter start it, then press Enter again).
4. Start the operator program:
   ```bash
   ./run_mujoco.sh monitor             # optional: check data, sends nothing (Ctrl+C to leave)
   ./run_mujoco.sh control --vision    # or without --vision
   ```
5. Optional camera and 3D view: `./run_rviz.sh`.

Keys in the MuJoCo window: **Enter** send, **Space** stop, **`` ` ``** reset target. Target: drag sliders, or double-click the orange ball and Ctrl+drag. In `--vision`, type a number, a class name or `any` in the terminal. `./run_mujoco.sh control --help` lists all options.

Shut down: close the window, `./run_vision.sh stop`, `./run_robot.sh stop`.

### Over SSH

The scripts for robot and vision, and `monitor`, work in an SSH session. To open a window from SSH, it appears on the **Jetson's monitor**:

```bash
export DISPLAY=:1 XAUTHORITY=/run/user/$(id -u)/gdm/Xauthority
./run_mujoco.sh control
```

Enter and Space then have to be pressed on the Jetson's keyboard. Someone must be logged in on the desktop.

### Troubleshooting

| Symptom | Cause and fix |
|---|---|
| `NO DATA` | `./run_robot.sh status`, robot power. From a Mac also the SSH tunnel and `run_vision.sh` |
| `FROZEN` | Brakes on, or driver lost RTDE after a robot reboot → `./restart_robot.sh` |
| `External Control program is not running` | Press Play, or press Enter once to start it |
| Program stops by itself after a few seconds | Driver stalls longer than `ROBOT_RECEIVE_TIMEOUT` → raise it |
| Driver exits, log says `speed_slider_mask ... RTDE client` | Disable EtherNet/IP and PROFINET on the pendant |
| `calibration parameters ... don't match` | Harmless: the driver uses nominal kinematics |
| `gripper ...: no Modbus answer` / `connection closed` | Compute Box power, `192.168.1.2/24` on the Jetson, another Modbus client |
| `nothing between the fingers`, `the object slipped out` | Gripper checks stopped the motion; re-place the object |
| `the cameras already run in another terminal` | Stop the other `ros2 launch` |
| Calibration never completes | All four markers must be visible; move the arm away |
| `/objects/status` says `RGB-D expired` | D435i sometimes starts its depth at the wrong rate → run `./run_vision.sh` again |
| D435i depth missing | It must be on a USB 3 port with its own cable. Hub port 1-2.4 of the Jetson is faulty |
| `MuJoCo is not built` | `./run_mujoco.sh build` |
| `cannot open display` or no window | Run in a desktop terminal, or set `DISPLAY` and `XAUTHORITY` as above |
| Objects stay unnamed (`?`) | `.venv-fusion`, weights, `logs/classifier.log` |
| `pendant External Control: connection refused` | `run_robot.sh` not running, or wrong Host IP / port |

Logs: `logs/driver.log`, `logs/bridge.log`, `logs/vision.log`, `logs/classifier.log`, `logs/export.log`.

---

## 12. Configuration

### 12.1 `.env` (read by `run_robot.sh`; variables already in the environment win)

| Key | Value | Meaning |
|---|---|---|
| `ROBOT_IP` | 192.168.0.100 | Robot |
| `HOST_IP` | 192.168.0.20 | Jetson address the robot connects back to |
| `GRIPPER_IP` | 192.168.1.1 | Compute Box; empty = no gripper |
| `USE_MOCK` | false | Simulated hardware |
| `UDP_PORT`, `CMD_PORT` | 9870, 9871 | Legacy UDP |
| `MAX_JOINT_VEL` | 2.0 rad/s | Speed limit enforced by the bridge |
| `MIN_DURATION` | 1.0 s | Minimum time of a `move` |
| `PATH_TOLERANCE` | 0.5 rad | Abort when a joint lags this far behind |
| `REQUIRE_PROGRAM` | true | Accept motion only while the pendant program runs |
| `ROBOT_RECEIVE_TIMEOUT` | 0.2 s | Robot stops the program if the driver is silent this long (driver default 0.04) |

The `.env` is tracked in git; on 2026-12-22 the one on the Jetson had no local changes.

### 12.2 `mujoco_control` options (`./run_mujoco.sh control ...`)

`--vision`, `--into-box`, `--pick`, `--demo`, `--target NAME` (default `mouse`), `--hover`, `--approach`, `--go-back`, `--at x,y,z`, `--turn`, `--lift`, `--cycles`, `--object` (width between fingers), `--force`, `--opening`, `--speed` (fraction of the limit), `--zspeed` (m/s), `--zmin`, `--amp`, `--duration`, `--no-gripper`, `--foxglove ws://host:port` (remote builds; the Jetson build uses ROS 2 by default).

---

## 13. Calibration

| Calibration | Stored in | Redo when | How |
|---|---|---|---|
| Fixed cameras ↔ robot | TF, history in `~/.ros/ur10_vision/` | automatic on start and when a camera moves | keep all four markers visible |
| Marker positions | `config/table_markers.yaml` | markers re-glued or robot moved | below |
| C920 lens | `models/camera_c920.yaml` | camera replaced | `linux/calibrate_camera.py` with [charuco_A4.pdf](charuco_A4.pdf), copy the numbers into the YAML |
| Wrist camera mount + table plane | `config/wrist_camera.yaml` | **every time the camera is re-strapped** | see below |
| Robot kinematics | `models/ur10_cb3.xml`, `ur10_calibration.yaml` | robot replaced | `ur_calibration`, then update the body transforms in the XML |
| Table and walls | `tools/make_profile_table.py`, `models/workspace.xml` | environment changes | edit and regenerate |

**Marker positions:** remove the gripper, run `./run_mujoco.sh mirror --no-gripper`, put the flange centre 5-10 mm above each marker centre with the pendant, write down the printed `flange mm` x and y into `table_markers.yaml` (metres), rebuild `ur10_vision`, restart vision.

**Wrist camera:** there is no script for this in the repository. The current values came from 10 pictures of the table markers (1.3 px RMS). To redo it, solve the hand-eye transform `tool0 → camera` from marker pictures taken at known flange poses.

Some of these values are **duplicated in code** and must be changed together:

| Value | Config | Copy in code |
|---|---|---|
| Table plane | `wrist_camera.yaml` `table` | `tableHeight()` in `controller.cpp` |
| Wrist camera position | `wrist_camera.yaml` `position` | `camera` constant in `into_box.cpp`, camera body in `rg2.xml` |
| Box size | `object_sizes.yaml` (height 0.105) | `SIZE` in `training/box.py` (height **0.110**, inconsistent) |

---

## 14. How to extend the project

### Add a new object class

1. With vision running and the ROS workspace sourced: `python3 training/collect.py`, then move the object around (about 40 positions).
2. The previous owner copied `out/dataset/raw` to a Mac for steps 3-5. They have not been run on the Jetson (`train.py` defaults to `--device mps`, pass `--device 0` here; 8 GB may require a smaller batch).
3. `python training/label.py out/dataset/raw`, check the `sheet_*.png` files, list bad pictures in `skip.txt`. For boxes use `label_box.py`.
4. Add the class to `CLASSES` in [training/build.py](../training/build.py). The labelling and synthetic-data code is written for `mouse` and `box`; extend it for your class.
5. `python training/build.py <labelled folders> out/dataset/yolo`, then `python training/train.py out/dataset/yolo`.
6. Put the new `models/yolo/table-seg.pt` on the Jetson and run `./run_vision.sh classifier`.
7. If its size is known, add `name: [length, width, height]` to `object_sizes.yaml` and give it a typical height in `typicalHeights()` in `table_search.cpp`.

### Add a new robot command

1. Parse and validate it in `ur10_bridge` (`checks.cpp`, with a test).
2. Dispatch it in `Bridge::execute` in `bridge.cpp`.
3. Send it from the program with `RobotLink::send` and show the reply.
4. Rebuild the bridge and the programs together.

### Add a new motion or mode

1. Add the option in `control_options.cpp` / `.hpp` (and the help text).
2. Write a planner function returning a `Plan` (joint path, `plan_step` = 0.4 s, optional grip events). Use `pick_plan.cpp` / `into_box.cpp` as examples.
3. Call it from `ControlApp::makePlan`; `sendPlan` already does velocity, collision and gripper checks.
4. Add tests to `test/test_motion.cpp`.

### Add a new ROS node or package

Put it in `ros2_ws/src/`. Read object poses from `/objects/detections` (frame `base`). To move the robot, publish to `/mujoco/command` **with a fresh `seen` value taken from `/mujoco/state`**, so that the bridge checks apply. Start it from a launch file or add it to `run_vision.sh`.

### Show a new topic in the operator program

Subscribe in `ros_transport.cpp` (native ROS 2, used on the Jetson). To keep remote operation working, also handle it in `object_stream.cpp` or `robot_link.cpp` (WebSocket, decode with `Cdr`) and check the `foxglove_bridge` topic whitelist in `dual_camera.launch.xml`.

### Add an obstacle

Add a `<geom class="obstacle">` to `models/workspace.xml` (`pos` = centre, `size` = **half** extents, frame `base`) and restart the program.

### Add a camera

Add its driver to a launch file and pick it by serial number or USB id, never "the first one found". For detection, add an entry to `calibration.yaml`; note that the calibration, sync and localization nodes currently assume exactly the two cameras `c920` and `d435i`, so a third one needs code changes.

### Replace the gripper or the robot

- Gripper: new class with the interface of `bridge::Gripper`, new MuJoCo model in place of `rg2.xml`, update `gripper_model.cpp` and the tool-length constants in `into_box.cpp`.
- Robot: `ur_type` in `start_driver.sh` and `jetson.sh`, new `models/*.xml`, joint limits in `checks.cpp`, link lengths in `arm_ik.cpp`.

### Code conventions

C++ for everything that runs in the loop, Python only for tracking, training and tools. Pure logic is kept separate from nodes and windows so it can be unit tested. The previous owner kept explanatory comments out of the code and put reasons in the documents.

---

## 15. Known problems, traps and open work

### Traps

- **OpenCV mix.** JetPack installed OpenCV 4.8 development files, ROS `cv_bridge` uses Ubuntu 4.6. **Always pass `-DOpenCV_DIR=$OPENCV46`** (see [10.1](#101-rebuild-after-a-change)). A build from an **empty** build folder without it succeeds and passes the tests but links OpenCV 4.6 **and** 4.8 at once (the linker warns `may conflict`). Incremental builds in the existing `ros2_ws/build` stayed on 4.6, as do the installed binaries. Check with `ldd <binary> | grep opencv_core`.
- **Kernel updates can remove Wi-Fi** (hand-built DKMS driver). Check `dkms status` afterwards.
- **8 GB of memory.** The full stack with RViz2 used about 5 GB. Build with `CMAKE_BUILD_PARALLEL_LEVEL=2`.
- `run_vision.sh` does not limit ROS discovery to this machine, so its topics can be visible on the network. The robot command topic is limited by `run_robot.sh`.
- Bridge and program protocol, and `.msg` files and `parseDetections`, must be changed together.
- The ROS TF of the arm uses **nominal** kinematics (`start_driver.sh` passes no calibration file), about 5.6 mm off. Use `/tcp_pose_broadcaster/pose` for the flange. Only `ros/hand/jetson.sh driver-real` passes the calibration.
- YOLO weights, object models (`tools/fetch_object_assets.py`), training data (`out/dataset`) and `.venv*` are **not in git**.
- A small box-shaped unknown object (height 65-145 mm, long side 45-150 mm) is assumed to be the `box`.
- Carried objects are not part of the collision check outside `--into-box`.

### Loose ends

- `restart_robot.sh` ends with a message that mentions the old `linux/mujoco_control.py`; use `./run_mujoco.sh control`.
- `docker-compose.yml` is from the old Mac-direct setup. It does not pass `GRIPPER_IP` and starts no `foxglove_bridge`, so today's Mac programs cannot use it.
- Vision accuracy has not been independently validated; numbers in [ros2_ws/README.md](../ros2_ws/README.md) are repeatability or training residuals.
- At release into the box, the box slid 1-2 cm in an early successful run.
- The wrist camera cable is not in the collision model. `--into-box` limits `wrist_3` to ±200° because of it; other modes do not.
- Hand teleoperation on real hardware is untested; follow the checklist in [HAND_JETSON.md](HAND_JETSON.md).
- Remote branch `feature/dual-camera-fusion` holds an unmerged experimental fusion node.

### Wrist depth, added on 2026-12-22 (not committed yet)

The classifier measures each object in the wrist picture with the depth stream (since 2026-12-22, `wrist_depth.cpp`). It fits the table plane in the same depth picture, so it works without the robot. The result is `depth` in `/wrist/objects/labels`. **Robot motion does not use it yet.**

- Tested with the arm standing still, about 0.51 m above the table: mouse height 31.9 mm (known: 32), box height 83.3 mm (known: 105). The thin rim of the box is measured about 22 mm too low.
- Not tested: a moving camera, and `depth.base` (robot coordinates), because the robot was out of order.
- Measurements and limits: [HANDOVER.md, chapter 12](HANDOVER.md).

### Next goal

Insert a real production part into the empty slots of a crate, with retries. Nothing for it is implemented yet. The part details are deliberately not published in this public repository; they are on the Jetson in `~/ur10_handover_private/next_goal.md`.

---

## 16. Other documents and what is outdated

| Document | Use it for | Outdated parts |
|---|---|---|
| [README.md](../README.md) | Current run procedure, network setup, demo options. Mostly written for Mac operation; see its section "Jetson에서 MuJoCo 실행" | Sections "0단계" to "2단계" describe the old Mac-direct cable and Docker setup |
| [ros2_ws/README.md](../ros2_ws/README.md) | Vision internals, tuning, measurement records | Topic list for objects is older than the classifier |
| [RG2.md](RG2.md) | Mounting and wiring the gripper | The introduction still says not verified on hardware (the last section records the 2026-12-18 success). Recommends 192.168.0.30; the box runs at 192.168.1.1 |
| [HAND_TELEOP.md](HAND_TELEOP.md), [HAND_JETSON.md](HAND_JETSON.md) | Hand control | - |
| [HANDOVER.md](HANDOVER.md) | History | Describes the December 10-15 Python setup |
| [linux/README.md](../linux/README.md), [linux/HANDOVER.md](../linux/HANDOVER.md) | Ubuntu-only variant | No gripper |
| [UR10_MuJoCo_Control_Report.pdf](UR10_MuJoCo_Control_Report.pdf) | English background on planning and collision checks | Describes the first Python/Docker architecture |

---

## 17. Handover checklist

For the person handing over (these are not in the repository):

- [ ] Give the Jetson login to the successor privately and **set a new, strong password**
- [ ] Add the successor's SSH key and remove old keys from `~/.ssh/authorized_keys`
- [ ] Tell how to reach the Jetson over Wi-Fi (address or hostname)
- [ ] GitHub access to `perman0519/ur10_example`
- [ ] Hand over the Jetson with its monitor, keyboard, cameras, switch and cables. `models/yolo/` and `out/dataset/` stay on it; keep a backup copy
- [ ] Compute Box web password, pendant passwords if any
- [ ] ArUco sheets, ChArUco board, OnRobot USB stick; return date of the rented RG2

For the successor, first day (on the Jetson):

- [ ] `./run_mujoco.sh mirror --demo` (no robot needed)
- [ ] `FOXGLOVE=false ./run_vision.sh`, `./run_rviz.sh`, `./run_mujoco.sh monitor`
- [ ] With the robot: `./run_robot.sh`, `mirror`, then a small slider move in `control` at 10 % speed
- [ ] Check that screen and reality agree (finger direction, table height) before using `--vision`
