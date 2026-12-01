# ros2_agv - AprilTag AGV navigation (ROS 2 Jazzy)



https://github.com/user-attachments/assets/473d22f0-fb7c-41f8-824c-9dae403e28df



A differential-drive AGV that navigates **only with AprilTags on the floor**. Every tag is a **node** of the AGV's internal map, every
lane between two tags is an **edge**. Two cameras (one in front, one underneath) detect the tags, TF turns each detection into the robot's
position, Dijkstra finds the shortest route over the tags, a lidar gate stops the robot in front of obstacles. You give a goal by clicking a
tag in RViz. No lidar map, no AMCL, no Nav2 is needed for the navigation itself.

This branch targets **ROS 2 Jazzy on Ubuntu 24.04** and a **real robot**. The Gazebo simulation (warehouse world, simulated
`agv_01`, Version 1) has been removed; the video and the results in section 8 come from that earlier Humble + Gazebo version.
The robot model `agv_01` (0.60 x 0.515 m) and the warehouse tag maps (282 tags / 444 orthogonal lanes) are kept as the default
configuration and as an example of what to build for your own site.
The Humble + Gazebo version stays in the git history (last commit before the port: `5c2db0b`).

---

## Contents
1. [Prerequisites](#1-prerequisites) · 2. [Install and build](#2-install-and-build) · 3. [What the robot must provide](#3-what-the-robot-must-provide) · 4. [Run the navigation](#4-run-the-navigation)
5. [Map the site (SLAM)](#5-map-the-site-slam) · 6. [Make a tag map for your site](#6-make-a-tag-map-for-your-site)
7. [How it works](#7-how-it-works) · 8. [Measured results](#8-measured-results) · 9. [Repository layout](#9-repository-layout) · 10. [Troubleshooting](#10-troubleshooting) · 11. [Known limits](#11-known-limits)

---

## 1. Prerequisites
* **Ubuntu 24.04** with **ROS 2 Jazzy** (`ros-jazzy-desktop`), see the [official install guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).
* A differential-drive robot with a 2D lidar, a downward camera and (optionally) a forward camera, and ROS 2 drivers for them (section 3).
* No separate AprilTag library is needed: the detector uses OpenCV's built-in AprilTag 36h11 dictionary (`cv2.aruco`, OpenCV 4.6 from Ubuntu or 4.7+ from pip).

## 2. Install and build
```bash
# 1. system packages
sudo apt update
sudo apt install -y git python3-colcon-common-extensions python3-rosdep \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-rviz2 \
  ros-jazzy-tf2-ros-py ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server \
  python3-opencv python3-numpy python3-scipy python3-pil python3-yaml
# slam-toolbox / nav2-map-server / teleop-twist-keyboard are only needed for section 5.

# 2. get the code (any folder works; the commands below assume ~/ros2_agv)
git clone -b jazzy https://github.com/vishalnaik37/AMR_fleet.git ~/ros2_agv
cd ~/ros2_agv

# 3. build (two packages: agv_tag_nav, my_bot_description)
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```
In **every new terminal** run `source ~/ros2_agv/install/setup.bash` first. With `--symlink-install`, edits to existing python / launch / yaml / rviz files apply on the next launch; **new files need a rebuild**.
(Optional: `sudo rosdep init; rosdep update; rosdep install --from-paths src --ignore-src -y` installs anything from the list above that is missing.)

## 3. What the robot must provide
The stack does not drive hardware itself. Start the robot's own drivers first; they must publish / accept:

| Topic / TF | Type | Notes |
|---|---|---|
| `/camera_down/image_raw`, `/camera_down/camera_info` | `sensor_msgs/Image` (`rgb8`, `bgr8` or `mono8`), `CameraInfo` | camera under the robot, looking at the floor; frame `camera_down_optical_frame`; calibrated intrinsics |
| `/camera/image_raw`, `/camera/camera_info` | same | forward camera (optional, helps between tags); frame `camera_front_optical_frame` |
| `/scan` | `sensor_msgs/LaserScan` | frame `lidar_1`; used by the safety stop and by SLAM |
| `/odom` + TF `odom -> base_footprint` | wheel odometry | |
| `/cmd_vel` | `geometry_msgs/Twist` | the motors; only `safety_stop` publishes here |

`robot_state_publisher` (started by the launches below from `my_bot_description/urdf/agv_01.urdf.xacro`) adds `base_footprint -> base_link -> sensors`.
If your robot's sensor positions differ, edit the xacro (`camera_front`, `camera_down`, `lidar_1` joints). If the motor driver publishes no `/joint_states`,
start `ros2 launch my_bot_description rsp.launch.py joint_state_publisher:=true` instead so the wheel frames exist (the stack does not need them).
Everything runs on the wall clock (`use_sim_time:=false`); pass `use_sim_time:=true` only when replaying a bag with `--clock`.

## 4. Run the navigation
### One command
```bash
ros2 launch agv_tag_nav agv01_navigation.launch.py tag_map:=/path/to/tag_map_mysite.yaml
```
This starts `robot_state_publisher`, the five navigation nodes and RViz. Put the robot so that a camera sees a tag and wait for
`localised from tag N (down)` in the terminal. Without `tag_map:=` it uses the warehouse example map (`layout:=ortho`, or `layout:=grid` for the older one with diagonal lanes).

### Give a goal
* **RViz (easiest):** in the top toolbar choose **2D Goal Pose** (or **Publish Point**) and click on a tag. The nearest tag within 0.6 m becomes the goal, a green line shows the route, an orange ball the goal. Clicking again while it drives re-plans.
* **Terminal:** `ros2 topic pub --once /agv/goal_node std_msgs/msg/Int32 "{data: 253}"` (`-1` cancels). Status: `ros2 topic echo /agv/status`.
* **Drive by hand:** `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_nav`. The commands pass through the lidar safety stop (speed capped at 0.5 m/s).

Status values: `TURN` (rotating to the lane), `DRIVE`, `CENTRE` (down camera centring on the tag), `BLOCKED` (lidar sees an obstacle, waits), `ARRIVED`.

### Options
```bash
ros2 launch agv_tag_nav agv01_navigation.launch.py rviz:=false      # without RViz
ros2 launch agv_tag_nav agv_tag_nav.launch.py tag_map:=<yaml> footprint_length:=0.60 footprint_width:=0.515   # the stack only (no robot_state_publisher)
```
Only one of the navigation / mapping launches may run at a time (both publish `map -> odom`).

## 5. Map the site (SLAM)
Used to get an occupancy map of the site once, so the tag grid can be designed on it.
```bash
ros2 launch agv_tag_nav agv01_mapping.launch.py     # robot_state_publisher + SLAM Toolbox + safety stop + RViz (not together with the navigation launch)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_nav     # second terminal: drive
```
Drive slowly and finish loops. Save the map:
```bash
src/agv_tag_nav/scripts/save_map.sh my_site        # -> src/agv_tag_nav/maps/my_site.pgm + .yaml + pose graph
```
On Jazzy, slam_toolbox is a lifecycle node; the launch uses slam_toolbox's own `online_async_launch.py`, which configures and activates it.

## 6. Make a tag map for your site
`src/agv_tag_nav/scripts/make_tag_ortho.py` turns an occupancy map (`.pgm` + `.yaml`) into a tag grid and the tags to print:
```bash
python3 src/agv_tag_nav/scripts/make_tag_ortho.py --map src/agv_tag_nav/maps/my_site.yaml --name my_site --tags-out ~/tags_my_site
```
* finds the **centre line of every aisle** in the map and puts a line of tags along it, plus a regular lattice for open floor;
* tags sit on the crossings; **lanes only join adjacent crossings**, so they are always parallel or perpendicular, never diagonal, never crossing mid-lane;
* a lane exists only where the robot (0.515 m wide) fits with margin, so tags on two sides of a rack are not connected;
* writes `config/tag_map_<name>.yaml` (tag id -> map x, y), `maps/<name>_preview.png` and, with `--tags-out`, one PNG per tag id.
  The tag nearest `--center` (default: the map origin) gets id 1, a good place to start the robot. `--bounds X0 X1 Y0 Y1` limits the area (default: the whole map).
* **Print** each tag so the **black square is 0.20 m** wide (the `tag_size` in the yaml). **Lay** it at its `x, y` with the printed `id` label at the
  bottom, i.e. the top edge of the tag pointing to the map's +y. Rebuild, then `... agv01_navigation.launch.py tag_map:=<path to the yaml>`.

`scripts/make_tag_grid.py` is the older generator (square lattice + diagonal lanes), same arguments.

---

## 7. How it works

### 7.1 Programs (package `agv_tag_nav` is the navigation stack)
| Program | Responsible for | In -> Out |
|---|---|---|
| `tag_map_node` | publishes where every tag is | tag map yaml -> static TF `map -> tag_<id>`, RViz markers |
| `tag_detector` | looks for tags in both cameras and measures each tag's pose | camera images + camera_info -> TF `camera -> det_<cam>_<id>` |
| `tag_localizer` | position of the robot from a seen tag | detections + TF -> TF `map -> odom` |
| `tag_navigator` | route planning and driving | goal tag -> Dijkstra over the graph -> `/cmd_vel_nav` |
| `safety_stop` | lidar protection with the real footprint | `/cmd_vel_nav` + `/scan` -> `/cmd_vel` |
| `graph.py`, `geom.py` | library: graph + shortest path, pose maths | |

The robot model package: `my_bot_description` (`agv_01` URDF + `rsp.launch.py`).

### 7.2 The frames (TF tree)
```
map ──(tag_localizer)──> odom ──(wheel odometry)──> base_footprint ──> base_link ──> camera_front_link ──> camera_front_optical_frame ──> det_front_<id>
 │                                                                              └──> camera_down_link  ──> camera_down_optical_frame  ──> det_down_<id>
 └──(static, from the tag map)──> tag_<id>
```
`map` is the site frame (the frame of the occupancy map and of the tag map). `tag_<id>` are the **known** positions of the tags. `det_<cam>_<id>` is the tag **as measured by a camera**.
`odom -> base_footprint` is the wheel odometry (smooth, but it drifts). The localizer's whole job is the one transform `map -> odom` that removes that drift.

### 7.3 How the camera TF is calculated
1. The detector finds the four corners of a tag in the image (OpenCV AprilTag 36h11 dictionary, sub-pixel corners) and reads its ID.
2. With the camera intrinsics from `camera_info` and the **known tag size (0.20 m black square)** it solves the perspective-n-point problem (`solvePnP`, IPPE square solver). The result is the tag's pose in the camera's optical frame, `T_cam_tag` (z forward, x right, y down).
3. It publishes this as the TF `camera_optical_frame -> det_<cam>_<id>`. The cameras are bolted to the robot, so TF chains it for free: `base_footprint -> ... -> det_<cam>_<id>` is the pose of the tag as seen **from the robot's centre**, `T_base_tag`.

### 7.4 How an AprilTag gives the robot its position
* **A 36h11 tag only encodes an ID (0 ... 586).** It does not contain coordinates. The coordinates live in the **tag map table** (`config/tag_map_*.yaml`: `id -> x, y, yaw` in the world frame) that every program loads. On the site you lay the tags at those coordinates (or survey where they ended up and write those coordinates into the table).
* Seeing tag `k`, the localizer knows two things: where the tag **is** (`T_map_tag`, from the table) and where it is **relative to the robot** (`T_base_tag`, measured). Therefore the robot is at
  `T_map_base = T_map_tag * inverse(T_base_tag)`.
* Only x, y and heading are used (flat floor). Then `T_map_odom = T_map_base * inverse(T_odom_base)` is published as TF `map -> odom`. Between tags the robot position is `map -> odom -> base_footprint`, i.e. the last correction plus wheel odometry.
* The checks that keep it from jumping around: the camera **underneath** sees a tag only from a few cm away, so its fix is exact and is always accepted; the **front** camera fix is used only within 2.5 m, blended in at 50 %, a jump larger than 0.6 m is ignored unless it repeats 8 times, and tags seen at a grazing angle are rejected (the tag's normal must point up). A detection whose TF has not arrived yet is retried for 1 s.

### 7.5 Navigation
* The graph is the tag map: nodes = tags, edges = lanes. The planner is Dijkstra on lane length, so the route follows lanes around racks.
* At every node the AGV follows the AGV rules: **stop, turn on the spot to the lane heading, drive the lane, centre on the next tag.** While driving it steers to a point 0.35 m ahead on the lane line (pure pursuit on the lane). Inside 0.3 m of the node it centres on the tag using the down camera (stop tolerance 2 cm; if the tag is not visible it falls back to the map position, 3 cm).
* A click in RViz picks the nearest tag. A new goal replaces the old one.

### 7.6 Safety stop
Between the navigator and the wheels, `safety_stop` checks the lidar against the **real footprint** (0.60 x 0.515 m including the wheels, +5 cm each side): in a corridor ahead of the nose it slows down and stops (stop distance = 0.08 m + 0.25 s * speed + speed^2 / 1.2), it blocks a turn that would sweep the body into an obstacle, caps the speed (0.5 m/s, 1.0 rad/s) and stops if the lidar or the commands go silent for 0.5 s. Everything that moves the robot (navigator, keyboard) goes through it.

## 8. Measured results
All numbers are from the earlier **ROS 2 Humble + Gazebo** simulation (removed from this branch), position error against Gazebo's ground truth. Small samples, not a long-run test. Nothing has been measured on a real robot yet.
* Start on tag 1: localised at once, error 0.2 cm.
* Out and back, 29 m each way over 16 tags (Version 2, tag 1 -> tag 253 -> tag 1): position estimate vs ground truth **mean 0.5 cm, max 4.7 cm** (outbound) and 4.6 cm (return), heading max 2.4 deg, stopped **1.8 cm** and **1.9 cm** from the goal tags; the return trip ended on tag 1 again with no accumulated drift.
* Another ~2 minutes of goals clicked by hand in RViz (Version 2): mean 0.6 cm, max 5.4 cm; no delocalisation.
* Version 1 (earlier tests, smaller robot): stops within 1.8 - 1.9 cm of the goal tag over routes of 4 m and 12 m.
* Once, during development, the position estimate drifted by about 1 m after the robot pushed against a shelf corner. The localizer now always accepts the exact fix from the camera underneath, so the next tag the robot drives over repairs such an error; this repair has not been verified with a real collision.

## 9. Repository layout
```
ros2_agv/
├── README.md  START.md  LICENSE  .gitignore
└── src/
    ├── agv_tag_nav/                  the navigation stack (nodes, launch files, tag maps, RViz views, tools)
    │   ├── agv_tag_nav/              python nodes (tag_detector, tag_localizer, tag_navigator, safety_stop, ...)
    │   ├── launch/                   agv01_navigation (everything), agv01_mapping (SLAM), agv_tag_nav (stack only), slam_mapping
    │   ├── config/                   tag maps: warehouse_ortho (default example), warehouse_grid (diagonal backup), slam params
    │   ├── maps/                     warehouse occupancy map (example) + previews of the tag grids
    │   ├── rviz/  scripts/           RViz views; make_tag_ortho.py, make_tag_grid.py, save_map.sh, stop_all.sh
    └── my_bot_description/           agv_01 robot model (URDF) + robot_state_publisher launch
```

## 10. Troubleshooting
| Symptom | Fix |
|---|---|
| nothing moves / no sensor data | check the drivers: `ros2 topic hz /scan`, `ros2 topic hz /camera_down/image_raw`, `ros2 run tf2_ros tf2_echo odom base_footprint` |
| `not localised yet (no tag seen)` | the robot must see one tag first: put it on a tag. Check `/agv/down/tags_debug` in RViz (the detection is drawn) |
| tags seen but the position is wrong | `camera_info` must be calibrated, the tag printed at 0.20 m, laid with the right orientation (section 6), and the camera joints in the xacro must match the robot |
| robot stops, status `BLOCKED` | the lidar sees something in the corridor ahead (RViz shows the red stop zone) |
| `STOP: no lidar data` | `/scan` silent for 0.5 s, or no TF `base_footprint -> <scan frame>` (robot_state_publisher not running / wrong frame name) |
| SLAM: no `/map` | `ros2 lifecycle get /slam_toolbox` must say `active`; it needs `/scan` and TF `odom -> base_footprint` |
| strange behaviour after a crash | stop leftovers first: `src/agv_tag_nav/scripts/stop_all.sh`, then start again |
| a goal does nothing | click closer than 0.6 m to a tag; only one goal is active, a new click replaces it |
| colcon: `No module named 'catkin_pkg'` | another `python3` (pyenv, `~/.local/bin`, conda) is first on `PATH`; build with Ubuntu's `/usr/bin/python3` |

## 11. Known limits
* Needs one tag in view to start (no global search); between tags it trusts the wheel odometry.
* The camera underneath sees only about 6 cm around a tag centre, the front camera about 1 m, so tags are 1 - 5 m apart.
* The single 2D lidar plane (about 0.29 m high) cannot see obstacles lower than that, such as pallets.
* Lanes are one lane per pair of tags and two-way; no multi-robot traffic management; no blocked-lane re-planning (it waits).
* Tested so far only in the earlier Gazebo simulation; on Jazzy it has been checked to build and start, not yet on a real robot.
* The lane-maker GUI (a separate project) is not part of this repository.

## License
Apache-2.0, see [LICENSE](LICENSE).
