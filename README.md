# yaskawa_GP25 — Camera-guided robot workcell (Yaskawa GP25 sim + AgileX PiPER)

ROS 2 Humble workspace for a camera-guided surface-treatment cell. A camera looks down on a plate,
paint/coating regions are detected, and the robot either moves to a clicked point or covers a whole
detected region with a zig-zag tool path.

The same software runs on two robots, and you can switch between them without changing code:

| Robot | Mode | Tool | Package |
|---|---|---|---|
| **Yaskawa Motoman GP25** | Simulated (Gazebo Classic 11 + MoveIt 2) | PushCorp AFD120 + SM1202 spindle | `yaskawa_moveit_config` |
| **AgileX PiPER** (6-DoF) | Real hardware over CAN | 10 cm test tool on the AgileX gripper | `piper_cell` |

---

## Features

- **MoveIt 2 motion planning**: Pilz PTP/LIN with OMPL fallback, and a configurable planning group, end-effector link and speed per robot
- **Click-to-move**: click a pixel in the camera image and the TCP moves there, using intrinsics, distortion and ray–plane intersection
- **Live region detection**: runs in a background thread, with an overlay and numbered closed boundaries in pixel and robot coordinates
- **Coverage paths**: click inside a detected region to cover it with a zig-zag raster (Cartesian path, re-timed to a safe speed)
- **RViz visualisation** of detected boundaries (`MarkerArray`) and coverage paths (`PoseArray`)
- **TCP test demo**: straight lines along X/Y/Z, then tilt, twist and cone moves around a fixed TCP point
- **Gazebo workcell**: table, safety cage, part and overhead and inspection cameras

---

## Repository layout

```
src/
├── yaskawa_moveit/              # shared robot-independent nodes
│   ├── src/yaskawa_moveit.cpp       # commander: /target_pose + /coverage_path -> MoveIt
│   ├── scripts/target_selector.py   # camera UI: detection, click-to-move, coverage paths
│   ├── scripts/send_target.py       # send a single pose from the terminal
│   ├── scripts/check_reach.py       # grid IK reachability check
│   ├── scripts/grinding_detection/          # submodule (detection v1)
│   └── scripts/updated_grinding_detection/  # submodule (detection, current)
├── yaskawa_moveit_config/       # GP25 MoveIt + Gazebo config
│   ├── config/   (SRDF, URDF xacro, ros2_control, controllers, limits)
│   ├── launch/gazebo.launch.py
│   ├── urdf/gp25_macro.xacro        # GP25 + flange adapter + AFD120 TCP
│   ├── meshes/afd120/               # full-detail AFD120 mesh (Git LFS)
│   ├── worlds/workcell1.world
│   └── models/table_image/
├── piper_cell/                  # PiPER real-hardware cell
│   ├── launch/piper_real.launch.py
│   ├── config/piper_commander.yaml, piper_tool.srdf
│   ├── urdf/piper_with_tool.urdf.xacro   # PiPER (with gripper) + world link + tool_tcp
│   └── scripts/piper_trajectory_bridge.py, tcp_control_demo.py
└── motoman_gp25_support/        # GP25 description (ROS 2 port of ROS-Industrial package)
```

---

## Requirements

- Ubuntu 22.04, **ROS 2 Humble**
- MoveIt 2, ros2_control and ros2_controllers, Gazebo Classic 11 with `gazebo_ros2_control`
- OpenCV and `cv_bridge` (Python)
- `git-lfs`, plus read access to the detection submodule repositories
- For the PiPER: a USB-CAN adapter and the [AgileX `piper_ros`](https://github.com/agilexrobotics/piper_ros) (humble branch) and `piper_sdk`

```bash
sudo apt install git-lfs python3-vcstool \
  ros-humble-moveit ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control ros-humble-cv-bridge
```

---

## Getting the code

```bash
git lfs install                         # once per machine, otherwise the AFD120 mesh is an empty pointer
mkdir -p ~/ros_ws/yaskawa_ws && cd ~/ros_ws/yaskawa_ws
git clone --recurse-submodules https://github.com/achbor-jm/yaskawa_ws.git src
```

If you cloned without `--recurse-submodules`:
```bash
cd src && git submodule update --init --recursive
```

For the PiPER, also clone `piper_ros` into `src/` (humble branch). Its MoveIt `joint_limits.yaml` files
need **float** acceleration limits (`max_acceleration: 2.0`, not `2`), with `has_acceleration_limits: true`, or the Pilz planner refuses to run.

## Building

Always build from the workspace root, **not** from `src/`:
```bash
cd ~/ros_ws/yaskawa_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

---

## Running the GP25 simulation

```bash
killall -9 gzserver gzclient 2>/dev/null
ros2 launch yaskawa_moveit_config gazebo.launch.py
```
This starts Gazebo with the workcell, `robot_state_publisher`, the controllers, `move_group`, RViz, the
camera TF and the commander.

Camera UI (simulated overhead camera):
```bash
ros2 run yaskawa_moveit target_selector.py --ros-args -p use_sim_time:=true
```

---

## Running the real PiPER

1. **Bring up CAN** (from the `piper_ros` folder):
   ```bash
   bash can_activate.sh can0 1000000
   ```
2. **Launch the cell** (driver, trajectory bridge, MoveIt, RViz, commander):
   ```bash
   ros2 launch piper_cell piper_real.launch.py
   ```
3. **Publish the camera pose.** Example for a camera looking straight down, 0.6 m above the base:
   ```bash
   ros2 run tf2_ros static_transform_publisher --x 0.30 --y 0.0 --z 0.60 \
     --qx 0.0 --qy 1.0 --qz 0.0 --qw 0.0 --frame-id base_link --child-frame-id camera_optical
   ```
   > Always pass `--qw` explicitly. It defaults to 1.0, and `(0,1,0,1)` is a 90° rotation, not 180°.
4. **Start the camera UI** with the real camera:
   ```bash
   ros2 run yaskawa_moveit target_selector.py --ros-args -p use_sim_time:=false \
     -p camera_info_file:=$HOME/arducam_calib/ost.yaml \
     -p plane_z:=0.0 -p tool_yaw_deg:=180.0 -p max_reach:=0.6
   ```

PiPER notes:
- If the arm doesn't respond to commands, it's probably in **teach mode** (`ctrl_mode 2`). Power-cycle the arm.
- "Tool pointing down" for the PiPER is **yaw 180°** (quaternion `0,1,0,0`). Yaw 0 is outside its joint limits.
- The PiPER can only hold the tool pointing down within a fairly narrow band of positions, because joint 5 has about ±70° of travel. If IK fails, try points slightly further out and higher.

---

## Camera UI (`target_selector.py`)

| Input | Action |
|---|---|
| **Left-click inside a yellow boundary** | Generate and send a coverage path for that region |
| **Ctrl + left-click** (or a click outside every region) | Move the TCP to that point at `hover` height |
| `m` | Toggle the detection overlay |
| `b` | Save all boundaries (pixels and robot XY) to `/tmp/boundaries.json` |
| `s` | Save the current frame to `/tmp/gazebo_frame.png` |
| `q` | Quit |

Main parameters. Lengths are in metres; most can be changed live with `ros2 param set /target_selector <name> <value>`:

| Parameter | Default | Meaning |
|---|---|---|
| `plane_z` | 0.75 | Work-surface height in `base_link`. **Set this for your setup** (see below) |
| `hover` | 0.05 | TCP height above the plane for single-point moves |
| `tool_yaw_deg` | 0.0 | Tool rotation about vertical (**180** for the PiPER) |
| `max_reach` | 1.6 | Clicks further from the base are rejected (use about 0.6 for the PiPER) |
| `path_spacing` | 0.02 | Distance between zig-zag lines |
| `edge_margin` | 0.01 | Distance kept from the region boundary |
| `path_height` | 0.03 | TCP height above the plane while tracing a coverage path |
| `lift_height` | 0.03 | Extra lift when hopping between separate strokes |
| `detect_scale` | 0.5 | Image downscale used for detection |
| `min_region_area_px` | 200 | Smaller regions are ignored |
| `boundary_epsilon_px` | 2.0 | Boundary simplification (0 = keep every point) |
| `camera_device` | 2 | `/dev/videoN` for the real camera |
| `camera_info_file` | "" | Intrinsics YAML (`camera_matrix`, `distortion_coefficients`) |

**Measuring `plane_z` (touch-off):** jog the arm until the tool tip just touches the plate, then run
`ros2 run tf2_ros tf2_echo base_link tool_tcp`. The printed z is your `plane_z`.

Detection uses the `updated_grinding_detection` submodule (`process_image`), with the calibration
`calibrations/calibration0.json`. Pass the calibration **name without `.json`**. If the file isn't found,
the library silently falls back to default values and usually detects nothing.

---

## Commander (`yaskawa_moveit`)

Subscribes to:
- `/target_pose` (`geometry_msgs/PoseStamped`): plan and move to a single pose (Pilz PTP, OMPL fallback)
- `/coverage_path` (`geometry_msgs/PoseArray`): hover → descend → Cartesian raster → retract

| Parameter | GP25 | PiPER (`piper_commander.yaml`) |
|---|---|---|
| `planning_group` | `yaskawa_arm` | `arm` |
| `ee_link` | `afd120_tcp` | `tool_tcp` |
| `workcell` | `gp25` (adds cage collision objects) | `none` |
| `approach_height` | 0.20 | 0.08 |
| `velocity_scaling` | 0.3 | 0.1 |
| `path_velocity_scaling` | 0.1 | 0.05 |

Send a single target from the terminal:
```bash
ros2 run yaskawa_moveit send_target.py 0.30 0.0 0.25 180     # X Y Z [yaw_deg]
```

---

## TCP test demo (`tcp_control_demo.py`)

The demo starts from the arm's **current** TCP pose. Move the arm to a comfortable tool-down pose first, with no joint near its limit. Then:
```bash
ros2 run piper_cell tcp_control_demo.py --ros-args -p line_dist:=0.03 -p tilt_deg:=10.0 -p velocity_scaling:=0.05
```
Sequence: Z line (tool down) → X line (tool pointing +X) → Y line (tool pointing +Y) → back to tool
down → rock about X and about Y → twist about vertical → cone around the fixed TCP. It pauses for **Enter** before
each step (`-p step_mode:=false` runs it straight through).

If the tool tip wanders during the fixed-TCP moves, the `tool_tcp` offset (`tcp_z` in
`piper_with_tool.urdf.xacro`) doesn't match the real tool length.

---

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `gzserver` dies right after "Loading gazebo_ros2_control plugin" | Broken `ros2_controllers.yaml`: everything must sit under `ros__parameters:` |
| Robot links invisible in Gazebo | `GAZEBO_MODEL_PATH` missing the support package's share folder |
| "That pixel does not hit the work plane" for every click | Wrong `plane_z` (above the camera), or a wrong camera TF rotation (`--qw`) |
| "Region too small …" | Same as above, or `path_spacing`/`edge_margin` too large for the region |
| "Coverage cannot reach hover point" | Pose outside the arm's IK (PiPER: check `tool_yaw_deg:=180`) |
| Pilz: "acceleration limit … not a double" | Integer limits in `joint_limits.yaml`; write `2.0`, not `2` |
| Video window goes dark | Something in the detection thread calls `cv2.imshow` / `destroyAllWindows` |
| Missing `joint7`, `joint8` warning (PiPER) | Gripper joints not published on `/joint_states` (known, non-blocking) |

---

## Credits and licences

- `motoman_gp25_support` is a ROS 2 port of the ROS-Industrial
  [motoman](https://github.com/ros-industrial/motoman) package; its original licence and authors are kept.
- The PiPER driver and description come from AgileX [`piper_ros`](https://github.com/agilexrobotics/piper_ros).
- The detection modules (`grinding_detection`, `updated_grinding_detection`) are maintained in separate
  repositories and included as Git submodules.