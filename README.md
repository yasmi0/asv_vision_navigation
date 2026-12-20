<div align="center">

# 🚤 ASV Vision Navigation

### Camera-only autonomous navigation for an Autonomous Surface Vehicle

![ROS 2](https://img.shields.io/badge/ROS_2-Gazebo-22314E?style=for-the-badge&logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3-3776AB?style=for-the-badge&logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-Vision-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white)
![Status](https://img.shields.io/badge/Status-Gazebo_testing-F59E0B?style=for-the-badge)

<img src="docs/media/gazebo_run.gif" alt="Robot running the mission in Gazebo" width="70%">

**[Demo](#1-demo)** · **[Mission](#2-robot-mission)** · **[How it works](#3-how-it-works)** · **[Run it](#7-installation-build-and-run)** · **[Configuration](#8-configuration-configpy)**

</div>

---

Autonomous navigation program for an **Autonomous Surface Vehicle (ASV)**, running in **ROS 2 + Gazebo**.

The robot navigates **using only a camera and odometry**. There is no GPS, no Gazebo ground truth, and no fixed waypoint coordinates. Every goal point (gate center, orbit point, parking point) is computed from what the camera sees.

### Highlights

| | |
|---|---|
| 👁️ **Camera-only perception** | Buoys, cubes, balls, and walls are detected by HSV color and located with camera geometry. |
| 🧭 **Odometry, not ground truth** | The robot pose comes from `/asv_robot/odom`; Gazebo's true pose is never used by the mission. |
| 🚪 **10-gate navigation** | Gate centers are computed from red-green buoy pairs, then followed with Hermite curves or A* and pure pursuit. |
| 📸 **Automatic photos** | The robot photographs the blue and green cubes by itself and saves the images. |
| 🅿️ **Autonomous parking** | It circles the blue cube, finds the 3 finish balls, and parks between them. |
| 🛡️ **Layered safety** | Collision avoidance, creeping while turning, anti-stuck, and a reversal limiter. |

---

## Table of contents

1. [Demo](#1-demo)
2. [Robot mission](#2-robot-mission)
3. [How it works](#3-how-it-works)
4. [Repository structure](#4-repository-structure)
5. [File descriptions](#5-file-descriptions)
6. [State machine flow](#6-state-machine-flow)
7. [Installation, build, and run](#7-installation-build-and-run)
8. [Configuration (`config.py`)](#8-configuration-configpy)
9. [Program output](#9-program-output)
10. [Troubleshooting](#10-troubleshooting)

---

## 1. Demo

> All images and videos are stored in the `docs/media/` folder.

### 1.1 Robot movement in Gazebo

![Robot moving in Gazebo](docs/media/gazebo_run.gif)

Full video: [docs/media/gazebo_run.mp4](docs/media/gazebo_run.mp4)

### 1.2 Robot camera view (with detection boxes)

![Robot camera screenshot](docs/media/camera_view.png)

Thick box = red/green gate buoy, thin box = cube/ball/disc, dashed line = wall, number = estimated distance (meters).

### 1.3 Visualization in RViz

![Robot in RViz](docs/media/rviz_run.gif)

Full video: [docs/media/rviz_run.mp4](docs/media/rviz_run.mp4)

### 1.4 Blue and green cube photos

These two photos are taken automatically by the robot once it is exactly in front of each cube (photo distance 0.55 m, facing the cube squarely).

| **Blue** cube photo | **Green** cube photo |
|---|---|
| ![Blue cube photo](docs/media/foto_biru.png) | ![Green cube photo](docs/media/foto_hijau.png) |

---

## 2. Robot mission

The robot must complete four stages in order, fully autonomously:

| Stage | Task | Completion condition |
|---|---|---|
| **1. Gates** | Pass through **10 gates**. One gate = a pair of buoys, one **red** and one **green**. The robot must go between them without touching the buoys. | 10 gates counted as passed |
| **2. Blue cube** | Find the blue cube, approach it, stop at photo distance, and **photograph it**. Then the robot **orbits the blue cube** and moves to its far side. | `foto_biru.png` saved, orbit finished |
| **3. Green cube** | Find the green cube, approach it, and **photograph it**. | `foto_hijau.png` saved |
| **4. Finish** | Find the **3 blue balls** (finish), then **park** between them (perpendicular to the line of balls, 0.28 m from the middle ball when the three balls are collinear) and straighten the heading. | Robot stops and the mission reports `done` |

Rules the code follows:
- Robot position comes from **odometry** (`/asv_robot/odom`), not ground truth.
- Object positions come from the **camera**, computed with camera geometry (camera height, field of view, horizon).
- `START_POSE` is only used to convert odometry (relative to the spawn point) into world coordinates.

---

## 3. How it works

```
Camera ──► vision.py ──► red/green blobs (for gates)
                    └──► blue/green/disc/wall shapes (for cube mission)

Odometry ──► main.py ──► world pose (x, y, yaw)

                  mission.py
        ┌────────────┴─────────────┐
   gate_nav.py                cube_mission.py
  (gate phase)        (photo, orbit, finish, parking phase)
        └────────────┬─────────────┘
                  (v, w, event)
                     │
                     ▼
        /cmd_vel  +  save photo when event = photo_*
```

The **gate phase** follows a *Perceive → Localize → Plan → Navigate* pattern:
1. **Perceive**: red/green buoys are detected by color, and their world position is computed from the pixel row of the buoy's base.
2. **Localize**: buoy positions are stored in a map (merged across frames; "ghost" buoys caused by odometry drift are removed).
3. **Plan**: a red-green pair is taken as a gate. The goal is its center point. The path uses a Hermite curve, or A* if the curve would collide.
4. **Navigate**: pure pursuit follows the path, with safety layers on top (collision avoidance, creeping while turning, anti-stuck).

The **cube phase** uses a state machine with 12 states (see [section 6](#6-state-machine-flow)).

---

## 4. Repository structure

```
asv_vision_navigation/
├── README.md                        # this document
├── .gitignore                       # files excluded from GitHub
├── CMakeLists.txt                   # ROS 2 build configuration
├── package.xml                      # package metadata and dependencies
│
├── config/
│   ├── asv_view.rviz                # RViz layout
│   └── bridge_parameters.yaml       # Gazebo <-> ROS 2 topic bridge
│
├── docs/
│   └── media/                       # images and videos for the README
│       ├── camera_view.png          #   robot camera screenshot + detection boxes
│       ├── foto_biru.png            #   blue cube photo result
│       ├── foto_hijau.png           #   green cube photo result
│       ├── gazebo_run.gif / .mp4    #   robot moving in Gazebo
│       └── rviz_run.gif / .mp4      #   robot moving in RViz
│
├── include/
│   └── asv_vision_navigation/       # (empty, package template default)
│
├── launch/
│   └── gazebo.launch.py             # starts Gazebo, the bridge, and the robot
│
├── model/
│   ├── robot.xacro                  # robot model (camera, wheels, sensors)
│   ├── field.xacro                  # field model
│   └── meshes/                      # robot 3D shapes
│       ├── base.STL                 #   body
│       ├── imu.STL                  #   IMU
│       ├── l_wheel.STL              #   left wheel
│       └── r_wheel.STL              #   right wheel
│
├── output/
│   └── nav_log.txt                  # navigation log (created at run time)
│
├── scripts/                         # ALL mission code (Python)
│   ├── main.py                      # main ROS 2 node
│   ├── mission.py                   # links the gate phase -> cube phase
│   ├── config.py                    # all parameters
│   ├── vision.py                    # color detection and camera geometry
│   ├── planner.py                   # grid + A*
│   ├── utils.py                     # helpers (wrap, clip, Log)
│   │
│   ├── gate_nav.py                  # PHASE 1: core gate navigation
│   ├── gate_map.py                  #   buoy map + gate selection
│   ├── gate_plan.py                 #   Hermite curve / A*
│   ├── gate_safety.py               #   collision avoidance, creeping, anti-stuck
│   │
│   ├── cube_mission.py              # PHASE 2: photo, finish, parking state machine
│   ├── cube_percept.py              #   object classification + memory
│   ├── cube_motion.py               #   basic motion, photo, orbit
│   ├── cube_finish.py               #   finish estimate + parking
│   │
│   ├── debug_view.py                # debug camera window
│   ├── ground_truth_tf.py           # RViz visualization (NOT used by the mission)
│   │
│   └── output/                      # results when run from scripts/
│       ├── foto_biru.png
│       ├── foto_hijau.png
│       ├── misi_log.txt
│       └── nav_log.txt
│
├── src/                             # (empty, package template default)
│
└── world/
    └── field.sdf                    # Gazebo world (field, gates, cubes, balls)
```

> Empty folders (`include/`, `src/`) are not uploaded to GitHub because git only stores files. The `output/` and `scripts/output/` folders hold run results; the `.txt` files inside are ignored by `.gitignore`.

---

## 5. File descriptions

### 5.1 ROS 2 and simulation files

| File | Purpose |
|---|---|
| `CMakeLists.txt`, `package.xml` | Define the ROS 2 package `asv_vision_navigation`, its dependencies, and the files installed by `colcon build`. |
| `launch/gazebo.launch.py` | One command to open Gazebo with the `field.sdf` world, spawn the robot, and start the topic bridge. |
| `config/bridge_parameters.yaml` | List of topics bridged between Gazebo and ROS 2 (camera, odometry, `cmd_vel`). |
| `config/asv_view.rviz` | Ready-to-use RViz layout (robot, TF, path trail). |
| `world/field.sdf` | 6 × 6 m walled field containing the red-green gates, the blue/green cubes, and the finish balls. |
| `model/robot.xacro` | Robot description: differential-drive wheels, front camera (0.11 m offset, 0.088 m height, 0.08 rad pitch), IMU. |
| `model/field.xacro`, `model/meshes/*.STL` | Field model and the 3D shapes of the robot body and wheels. |

### 5.2 Mission code (`scripts/`)

#### Core

| File | Purpose |
|---|---|
| **`main.py`** | ROS 2 node `asv_mission`. Subscribes to the camera and odometry, converts odometry into a world pose, calls `Mission.update()` 30 times per second, and publishes `/cmd_vel`. Saves a photo on the `photo_blue` or `photo_green` event, and shuts the node down on the `done` event. |
| **`mission.py`** | Links the two phases. While fewer than 10 gates are passed, it calls `GateNavigator`. After that, it calls `CubeMission`. Returns `(v, w, event)`. |
| **`config.py`** | The single place for parameters: topic names, field size, camera parameters, HSV color ranges, photo distance, orbit, parking, and debug switches. See [section 8](#8-configuration-configpy). |
| **`utils.py`** | Helpers: `wrap` (angle to −π..π), `clip` (limit a value), and the `Log` class (writes logs, can be disabled with `DEBUG_LOG`). |

#### Vision and general planning

| File | Purpose |
|---|---|
| **`vision.py`** | HSV color detection. `detect_blobs` finds red/green buoys (merged blobs are split into circles), `perceive` filters out background and non-round shapes, `detect_shapes` finds whole blue/green objects, the finish disc, and the wall line. `pixel_to_world` converts pixels to world coordinates using the camera geometry. |
| **`planner.py`** | Occupancy grid (`Grid`), A* path finder (`astar`), path shortener (`shortcut`), and path point densifier (`resample`). Obstacles come from the camera only. |

#### Phase 1: gate navigation

| File | Purpose |
|---|---|
| **`gate_nav.py`** | The `GateNavigator` class (core). Contains `step` (one control cycle), `_follow` (pure pursuit), `_check_passed` (detects that a gate has been passed), `_update_gate` (decides whether to switch the goal), and `_search_gate` (searches when no gate is visible). |
| **`gate_map.py`** | Red/green buoy map from the camera and gate selection. Merges detections across frames, removes ghost buoys, pairs red with green to form gates, and rejects pairs that would "skip over" a closer gate (`_skips_buoy`). |
| **`gate_plan.py`** | Path planning: Hermite curve to the gate mouth, A* if the curve fails, then to the center point and the exit point. The gate mouth is shifted back on sharp turns so the robot straightens first. |
| **`gate_safety.py`** | Safety: avoids buoys that are too close (`_safety`), turns while creeping forward so the wheels don't get stuck (`_creep`), and briefly reverses if idle for 2 seconds (`_anti_stuck`). |

#### Phase 2: photo, orbit, finish, parking

| File | Purpose |
|---|---|
| **`cube_mission.py`** | The `CubeMission` class: a 12-state state machine plus safety (`_protect`, `_limit_reversal`). One `_do_*` function per state. |
| **`cube_percept.py`** | Perception: distinguishes cubes from finish balls (`classify`), and remembers the positions of the blue/green cubes, finish balls, and the disc. |
| **`cube_motion.py`** | Basic motion: `_goto` (go to a point), `_via` (intermediate point when blocked), `_avoid` (avoid), `_search` (rotate and explore), `_approach_cube` (approach and photograph), `_orbit` (circle the blue cube in one smooth arc). |
| **`cube_finish.py`** | Finish location estimate (`_plan_finish`), tracker for the finish direction currently in view, and the parking planner for the 3 blue balls (`_plan_park`). |

#### Helper tools (not part of the mission logic)

| File | Purpose |
|---|---|
| **`debug_view.py`** | The "ASV kamera" window: camera frame with detection boxes and mission status. Turns itself off automatically when there is no display. Disable manually: `SHOW_CAMERA = False`. |
| **`ground_truth_tf.py`** | For RViz only. Reads the true pose from Gazebo and publishes TF and a path trail. **Not used by the mission.** |

---

## 6. State machine flow

### 6.1 Gate phase (`mission.py`)

```
search_gate ◄──► approach_gate      (repeated until 10 gates are passed)
```

### 6.2 Cube phase (`cube_mission.py`)

```
cari_biru ─► dekati_biru ─(blue photo)─► belakang_biru ─► dekati_hijau ─(green photo)─►
    ▲            │                          (orbit)            ▲
    └────────────┘ (lost)                     └─► cari_hijau ──┘

─► ke_finish ─► cari_finish ─► menuju_parkir ─► lihat_ulang ─► parkir ─► luruskan ─► selesai
```

| State | What the robot does |
|---|---|
| `cari_biru` | Rotates in place to find the blue cube. |
| `dekati_biru` | Approaches to 0.55 m, pauses briefly, takes the photo. |
| `belakang_biru` | Circles the blue cube in one smooth arc to its far side. |
| `cari_hijau` | Searches for the green cube if it is not yet visible. |
| `dekati_hijau` | Approaches, pauses briefly, takes the photo. |
| `ke_finish` | Heads to the estimated finish location, or to the finish disc if it is visible. |
| `cari_finish` | Rotates and explores until the 3 blue balls are visible. |
| `menuju_parkir` | Goes to the parking start point (`pre`). |
| `lihat_ulang` | Re-measures the ball positions from close range (compensates for odometry drift). |
| `parkir` | Drives forward to the parking point between the balls. |
| `luruskan` | Rotates in place to straighten the heading. |
| `selesai` | Stops; the node shuts down. |

---

## 7. Installation, build, and run

### Prerequisites
- Ubuntu with ROS 2 Jazzy and Gazebo (`gz`)
- ROS packages: `ros_gz_bridge`, `cv_bridge`
- Python 3: `numpy`, `opencv-python`

### Get the code and build

```bash
cd ~/ros2_ws/src
git clone https://github.com/yasmi0/asv_vision_navigation.git
cd ~/ros2_ws
colcon build --packages-select asv_vision_navigation
source install/setup.bash
```

### Run

Terminal 1, simulation:
```bash
ros2 launch asv_vision_navigation gazebo.launch.py
```

Terminal 2, mission:
```bash
ros2 run asv_vision_navigation main.py
# or directly:
python3 ~/ros2_ws/src/asv_vision_navigation/scripts/main.py
```
> Adjust this command to match how `main.py` is installed in `CMakeLists.txt`.

Terminal 3, optional (RViz view from ground truth):
```bash
python3 ~/ros2_ws/src/asv_vision_navigation/scripts/ground_truth_tf.py
rviz2 -d ~/ros2_ws/src/asv_vision_navigation/config/asv_view.rviz
```

### Quick test of the photo mission only
In `config.py`, set `START_PHASE = 'foto'` so the robot goes straight to the cube stage.

---

## 8. Configuration (`config.py`)

| Parameter | Default | Purpose |
|---|---|---|
| `TOPIC_POSE`, `TOPIC_CMD_VEL`, `TOPIC_CAMERA` | `/asv_robot/odom`, `/cmd_vel`, `/camera/image_raw` | ROS topic names. |
| `START_POSE` | `(2.4, -2.1, π/2)` | Spawn point, used to convert odometry into world coordinates. |
| `CAMERA_*` | from `robot.xacro` | Camera parameters. **Recalibrate if the camera model changes.** |
| `COLOR_RANGES` | HSV ranges | Color limits for red, green, blue, and the disc. **Tune to the Gazebo lighting.** |
| `START_PHASE` | `'gerbang'` | `'gerbang'` = full mission, `'foto'` = jump straight to the photo stage. |
| `NUM_GATES` | `10` | Number of gates. |
| `GATE_PASS_ALONG` | `0.05` | Distance past the gate plane for it to count as passed. Safe range 0.05–0.12. **Must be < 0.15.** |
| `PHOTO_DISTANCE` | `0.55` | Photo distance to the cube (m). |
| `FINISH_HINT_ANGLE`, `FINISH_HINT_DIST` | `44°`, `3.0 m` | Estimated finish location relative to the cubes. `FINISH_HINT_DIST = 0` = camera only. |
| `BLUE_BYPASS` | `'auto'` | Side of the blue cube to pass: `auto`, `kanan` (right), `kiri` (left). |
| `ORBIT_R` | `0.50` | Orbit radius around the blue cube (m). |
| `ORBIT_SPEED` | `0.13` | Orbit speed (m/s). |
| `ORBIT_GAIN` | `0.7` | Orbit turning gain. |
| `ORBIT_LOOKAHEAD` | `0.7` | Distance of the target point ahead of the robot on the orbit circle (rad). |
| `PARK_GAP` | `0.28` | Parking distance from the middle ball (m). |
| `SHOW_CAMERA` | `True` | Debug camera window. |
| `DEBUG_LOG` | `True` | Write `nav_log.txt` and `misi_log.txt`. |

---

## 9. Program output

Saved in the `output/` folder (or `scripts/output/`):

| File | Contents |
|---|---|
| `foto_biru.png` | Blue cube photo, taken on the `photo_blue` event. |
| `foto_hijau.png` | Green cube photo, taken on the `photo_green` event. |
| `nav_log.txt` | Gate phase log (pose, buoy map, gate candidates, decisions). |
| `misi_log.txt` | Cube phase log (state, cube positions, balls). |

> If something goes wrong in Gazebo, read `nav_log.txt` and `misi_log.txt`.

---

## 10. Troubleshooting

| Symptom | Cause and fix |
|---|---|
| `AttributeError: GATE_PASS_ALONG` | `config.py` is missing that constant. Add `GATE_PASS_ALONG = 0.05`. |
| Robot never counts a gate as passed | `GATE_PASS_ALONG` is too large. It must be < 0.15. |
| Program exits by itself without a display | Set `SHOW_CAMERA = False`. Without `DISPLAY`, the window is turned off automatically. |
| Cube not detected / wrong color | Tune `COLOR_RANGES` to the lighting. |
| Object distances are off | Recalibrate `CAMERA_*` to match `robot.xacro`. |
| Robot brushes against a gate buoy | Read `nav_log.txt` from the moment it happened for analysis. |
