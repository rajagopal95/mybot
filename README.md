# 🚜 Forklift AMR — ROS 2 SLAM & Nav2 Navigation Stack

A ROS 2 workspace for **forklift AMR simulation, mapping, localization, and autonomous navigation**. It supports a comparative 2D SLAM study using **SLAM Toolbox** and **Cartographer**, together with a Nav2 navigation pipeline tuned for the forklift's long footprint and narrow warehouse aisles. The navigation stack uses Smac 2D planning, Regulated Pure Pursuit (RPP), EKF-fused odometry, LiDAR, and ultrasonic obstacle sensing.

The workspace is developed and tested using **ROS 2 Humble on Ubuntu 22.04**.

The repository and ROS package names still use the `mybot` prefix for compatibility; the supported robot described and launched by this README is the forklift AMR.

> **Single supported robot model:** the forklift AMR. The `mapping.sh` and `start.sh` scripts launch this model directly; there is no robot-selection argument or menu. ROS package and workspace names retain the existing `mybot_*` / `mybot_ws` naming.

---

# 📌 Overview

`mybot_ws` simulates a differential-drive forklift in Gazebo and supports two interchangeable SLAM backends. You can map an environment with either backend, save the occupancy grid, then use that map for autonomous navigation with Nav2.

The workspace contains:

- Forklift AMR robot description (URDF/Xacro) and STL meshes
- Gazebo simulation worlds (hospital, room, warehouse) and AWS warehouse models
- Two SLAM backends (SLAM Toolbox, Cartographer)
- Nav2-based navigation with EKF-fused odometry
- Smac 2D global planning and Regulated Pure Pursuit path following, tuned for the forklift; MPPI and DWB are configured as alternate controller plugins
- A custom behavior tree: follow with RPP; on failure, clear the local costmap and replan. MPPI and DWB are configured as alternate controllers but are not called by the active behavior tree
- Interactive map-saving script
- Shell scripts for one-command mapping, navigation, verification, and cleanup (`mapping.sh` and `start.sh` are forklift-only)
- `mybot_control`: record points in RViz, drive to them from a menu, and pick up and drop a pallet using an AprilTag

---

# 🚀 Features

- 🚜 Forklift AMR simulation with a rectangular wheel-to-fork footprint
- 🗺️ Multiple SLAM algorithms — SLAM Toolbox, Cartographer
- 🚀 ROS 2 Nav2 navigation stack (Smac 2D planner, RPP primary controller, MPPI and DWB alternate plugins)
- 🔁 Rotate-to-heading path following: the robot turns towards a goal and drives forward
- 📦 AprilTag pallet docking, fork lift and drop from a terminal menu
- 🌲 Custom behavior tree: RPP path following, then local costmap clearing and replanning on failure; no automatic MPPI / DWB fallback
- 📡 Ultrasonic range layer in the local costmap for obstacles below the lidar plane
- 🚧 Optional keepout zones to block specific narrow gaps
- 📍 Localization with initial pose estimation
- 🌍 Gazebo simulation with selectable worlds (hospital, room, small warehouse)
- 📊 RViz visualization
- 💾 Interactive map-saving script
- 📄 Log generation, with one log file per node
- 🛠️ One-command mapping / navigation / verify / kill scripts
- 🩺 AMCL localization debug script (`debug_amcl.sh`)

---

# 🛠️ Technology Stack

| Component | Technology |
|---|---|
| Operating System | Ubuntu 22.04 |
| Middleware | ROS2 Humble |
| Programming | Python |
| SLAM | slam_toolbox, Cartographer |
| Navigation | ROS2 Navigation Stack (Nav2) |
| Global planner | Smac 2D (`SmacPlanner2D`, id `GridBased`) |
| Local controller | Regulated Pure Pursuit (primary, id `FollowPath`); MPPI and DWB are configured alternates, not selected by the active behavior tree |
| Sensor Fusion | robot_localization (EKF) |
| Visualization | RViz2 |
| Simulation | Gazebo Classic |
| Build System | Colcon |

---

# 📂 Project Structure

```text
mybot_ws/
└── src/
    └── mybot/
        ├── mybot_control/            # Saved points, navigation menu, pallet docking
        │   ├── config/
        │   │   ├── points.yaml
        │   │   └── tags.yaml
        │   └── scripts/
        │       ├── collect_clicked_points.py
        │       ├── navigate_points.py
        │       ├── pallet_dock.py
        │       ├── reverse_to_apriltag.py
        │       └── add_fork_collision.py
        ├── mybot_description/        # Forklift AMR description and meshes
        │   ├── meshes/               # STL meshes
        │   └── urdf/
        │       ├── fork_redesigned.urdf.xacro
        │       ├── fork_redesigned_ultrasonic.urdf.xacro
        │       ├── fork_redesigned_ultrasonic_sensor.urdf.xacro
        │       └── fork_robot.urdf.xacro
        ├── mybot_gazebo/             # Gazebo worlds, models, launch, controllers
        │   ├── config/
        │   │   ├── controllers.yaml
        │   │   ├── fork_controllers.yaml
        │   │   └── fork_scan_filter.yaml
        │   ├── launch/
        │   │   └── fork_gazebo.launch.py
        │   ├── models/               # AWS RoboMaker warehouse models
        │   ├── scripts/
        │   └── worlds/
        │       ├── hospital.world
        │       ├── room.world
        │       ├── small_warehouse.world
        │       └── no_roof_small_warehouse.world
        ├── mybot_navigation/         # Nav2 launch, params, EKF, behavior tree, RViz config
        │   ├── behavior_trees/
        │   │   └── navigate_static_replan_w_recovery.xml
        │   ├── config/
        │   │   ├── ekf.yaml
        │   │   └── nav2_params.yaml
        │   ├── launch/navigation.launch.py
        │   └── rviz/nav2.rviz
        ├── mybot_slam/               # SLAM Toolbox + Cartographer
        │   ├── config/
        │   │   ├── cartographer.lua
        │   │   ├── ekf.yaml
        │   │   ├── mapper_params_online_async.yaml
        │   │   ├── scan_filter.yaml
        │   │   └── slam_params.yaml
        │   ├── launch/
        │   │   ├── slam.launch.py
        │   │   ├── online_async_launch.py
        │   │   └── cartographer.launch.py
        │   ├── maps/
        │   ├── rviz/
        │   │   ├── slam.rviz
        │   │   └── fork_mapping.rviz
        │   └── scripts/
        │       └── save_map.py
        ├── logs/
        ├── mapping.sh
        ├── start.sh
        ├── split_node_logs.py
        ├── verify.sh
        ├── debug_amcl.sh
        ├── kill.sh
        └── README.md
```

---

# ⚙️ Installation

## Prerequisites

- Ubuntu 22.04
- ROS2 Humble
- Nav2
- Gazebo
- RViz2
- SLAM Toolbox
- Cartographer
- robot_localization

Install required ROS2 packages:

```bash
sudo apt update

sudo apt install \
ros-humble-slam-toolbox \
ros-humble-cartographer \
ros-humble-cartographer-ros \
ros-humble-navigation2 \
ros-humble-nav2-bringup \
ros-humble-nav2-smac-planner \
ros-humble-nav2-regulated-pure-pursuit-controller \
ros-humble-nav2-mppi-controller \
ros-humble-nav2-dwb-controller \
ros-humble-robot-localization \
ros-humble-teleop-twist-keyboard \
ros-humble-rviz2
```

The forklift launch file also uses `gazebo_ros`, `gazebo_ros2_control`, `controller_manager`, `xacro` and `laser_filters`. If any are missing:

```bash
sudo apt install \
ros-humble-gazebo-ros-pkgs \
ros-humble-gazebo-ros2-control \
ros-humble-ros2-control \
ros-humble-ros2-controllers \
ros-humble-xacro \
ros-humble-laser-filters \
ros-humble-gazebo-plugins \
ros-humble-apriltag-ros
```

---

# 📥 Create the Workspace and Clone the Repository

First create the workspace named `mybot_ws`, with a `src` folder inside it, then clone the repo into `src`:

```bash
mkdir -p ~/mybot_ws/src
cd ~/mybot_ws/src
git clone -b nav-reverse https://github.com/rajagopal95/mybot.git
cd ~/mybot_ws
```

The repository is cloned into `~/mybot_ws/src/mybot`. The ROS package names (`mybot_description`, `mybot_gazebo`, `mybot_navigation`, `mybot_slam`, and `mybot_control`) are retained even though the supported robot model is the forklift AMR.

---

# 🔨 Build the Workspace

```bash
colcon build --symlink-install
source install/setup.bash
```

For every new terminal:

```bash
source ~/mybot_ws/install/setup.bash
```

If you do not build with `--symlink-install`, rebuild after every edit. Gazebo and the launch files read the installed copy, not the files in `src`. This includes `nav2_params.yaml` and the behavior tree XML: if a change has no effect, the launch is reading an old copy from `install/`.

## ROS 2 environment

Use the same DDS settings in every terminal, for example in `~/.bashrc`:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=43
export ROS_LOCALHOST_ONLY=1    # 1 = this PC only, 0 = allow other machines
```

`ROS_LOCALHOST_ONLY` accepts only `0` or `1`. A terminal on a different `ROS_DOMAIN_ID` sees none of the running nodes, so `ros2 topic list` looks empty and `view_frames` shows a partial tree.

---

# 🆕 Recent Changes (`nav-reverse`)

- **Drive wheels** use the torque-limited `libgazebo_ros_diff_drive` plugin instead of `gazebo_ros2_control`, which now drives only the fork slider.
- **Collisions:** wheels and casters are spheres and the fork tines are boxes. The body mesh collisions were removed because the robot slid with them.
- **Odometry:** the plugin publishes Gazebo's true pose (`odometry_source` 1). Its reported velocity had the wrong sign in testing, so both EKF files use changes in pose (`odom0_differential: true`) instead.
- **Nav2:** reversing off, rotate-to-heading on; AMCL alphas `0.05`, random recovery particles off.
- **`mybot_control`:** points are kept in collection order, and `all` picks up and drops the pallet.
- **Pallet:** an AprilTag pallet is part of the warehouse world.

## Known limitations

- Using the true pose is a simulation shortcut. A real robot needs wheel odometry, so the EKF settings must be changed back for hardware.
- The robot does not turn exactly about the middle of its drive axle.
- The body has no collision shape, so it passes through obstacles it touches.
- AMCL heading jumps on turns were seen; the new settings are not yet confirmed to fix them.
- `tags.yaml` lists a 0.15 m tag, but `pallet_dock.py` uses 0.12 m, which matches the pallet model.

---

# 🧭 Quick Start Tutorial

Mapping and navigation revolve around four scripts: `verify.sh`, `mapping.sh`, `start.sh`, and `kill.sh`. Pallet handling uses the `mybot_control` package (step 4).

## 1. Verify your setup

Before your first run, confirm dependencies and the workspace are ready. After building the workspace, source the environment and enter the repository directory before running the scripts:

```bash
cd ~/mybot_ws
source install/setup.bash
cd ~/mybot_ws/src/mybot

bash verify.sh
```

It checks the ROS 2 Humble environment, required and forklift packages, Gazebo, the built workspace packages, the helper scripts, and saved maps. Missing packages are listed with a ready-to-run `sudo apt install` command. It exits with code `1` if a required check fails.

## 2. Mapping — `mapping.sh`

```bash
bash mapping.sh
```

The script always launches the forklift through `fork_gazebo.launch.py`; it has no robot argument or robot-selection menu. The launch file defaults to `fork_redesigned.urdf.xacro` in `mybot_description/urdf` and `no_roof_small_warehouse.world`. Mapping opens the forklift RViz config (`fork_mapping.rviz`: frames, robot model, `/scan` and `/map`); the SLAM launches use `use_rviz:=false` so only one RViz instance opens.

You'll be prompted to choose a SLAM backend:

```text
Select mapping method:

1) SLAM Toolbox
2) Cartographer

Enter your choice [1-2]:
```

| Choice | Backend | Notes |
|---|---|---|
| `1` | **SLAM Toolbox** | Lightweight 2D lidar SLAM, good default |
| `2` | **Cartographer** | Pose-graph SLAM, strong loop closure on larger maps |

Each choice launches Gazebo, the robot model, the selected SLAM package, RViz, and a teleop terminal. Drive the robot around until the environment is fully mapped.

### Save the map

```bash
ros2 run mybot_slam save_map.py
```

```text
Enter map name:
warehouse
```

Saved to `mybot_slam/maps/warehouse.pgm` and `warehouse.yaml`.

## 3. Navigation — `start.sh`

Start navigation with an optional saved map:

```bash
bash start.sh warehouse          # maps/warehouse.yaml
bash start.sh /tmp/test.yaml     # full path
bash start.sh                    # lists maps and asks; Enter = default map
```

The only argument is the map: a name from `mybot_slam/maps` (with or without `.yaml`) or a full path. The map is checked before anything is killed or launched, so a wrong name just prints the list of available maps. `bash start.sh -h` shows the usage.

Old commands such as `bash start.sh forklift warehouse` no longer work: `forklift` is now read as the map name and gives "Map not found".

The script cleans up old processes with `kill.sh`, starts Gazebo with the forklift launch file, waits 10 seconds, then starts Nav2 with the selected map. With no map argument, `navigation.launch.py` uses its default map (`hospital.yaml`). Note that `fork_gazebo.launch.py` defaults to `no_roof_small_warehouse.world`, so the default map and default world may not correspond. Pass a map explicitly that was generated in the world you are launching. Use a map made with the same world and robot you navigate with. For example, map the warehouse with `bash mapping.sh`, save it as `warehouse`, and then run `bash start.sh warehouse`.

**In RViz:**
1. The launch file publishes an initial pose automatically by default (`auto_initial_pose:=true`, x=0, y=0, yaw=0). Use **2D Pose Estimate** → click + drag on the robot's actual position/heading when the default pose is not correct.
2. Click **Nav2 Goal** → click + drag on the target position/heading.

If the robot does not localize (no `map → odom` transform, or the pose does not update), run the AMCL checks:

```bash
bash debug_amcl.sh
```

## 4. Pallet pick and drop — `mybot_control`

Keep `start.sh` running and open new terminals. In each one:

```bash
source ~/mybot_ws/install/setup.bash
```

> The point scripts use `/home/raja/mybot_ws/src/mybot/mybot_control/config/points.yaml`. On another computer, change `POINTS_FILE` at the top of both scripts.

### a. Record the points (only when they change)

```bash
ros2 run mybot_control collect_clicked_points.py
```

In RViz set the Fixed Frame to `map`, choose **Publish Point**, click a place, then type its name in the terminal: `dock`, `load_station`, `sub_point` or `unload_point`. Sub points are numbered automatically. The saved heading is the robot's current heading, not the direction of the click. Press Ctrl+C when finished.

**The order in `points.yaml` is the driving order.** To change it, reorder the entries or delete them and record again. The saved order is:

```text
dock → sub_point_1 → sub_point_2 → load_station → sub_point_3 → unload_point
```

### b. Drive, pick up and drop

```bash
ros2 run mybot_control navigate_points.py
```

| Input | Action |
|---|---|
| number or name | Drive to that point, stopping at each point on the way |
| `all` | Drive every point in order; pick up at `load_station`, drop at `unload_point` |
| `pick` | Find the tag, reverse the forks into the pallet, lift |
| `lift` / `lower` | Raise the forks (`FORK_UP`) or return them to `FORK_DOWN` |
| `drop` | Lower the forks, then drive forward about 0.6 m |
| `reload` | Read `points.yaml` again |
| `q` | Quit |

> **Keep the area around `unload_point` clear.** `drop` drives forward without checking for obstacles, and Nav2 accepts any final heading.

### c. Dock on the pallet by itself

`pick` runs this for you. To test docking alone, first drive near the pallet and make sure no Nav2 goal is active:

```bash
ros2 run mybot_control pallet_dock.py
```

It starts its own `apriltag_node`, turns until it sees tag ID 0 (36h11, 0.12 m), then reverses onto the pallet. The warehouse world already contains the tagged pallet (`models/pallet_tag`). If the final position is short or deep, adjust the `stop_distance` parameter (default 0.47 m).

| Message | Meaning |
|---|---|
| `Obstacle behind, waiting` | A rear ultrasonic sensor reads under 0.25 m |
| `SAFETY STOP` | It drove too far, took too long or moved away from the tag |
| `Could not line up after 3 retries` | Alignment failed |

### d. Move the forks by hand

The slider points downwards, so **a more negative value is higher**.

```bash
ros2 topic pub --once /fork_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [-0.12]}"   # up
ros2 topic pub --once /fork_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.02]}"    # pick / drop height
```

| Setting | Where | Value |
|---|---|---|
| `FORK_DOWN` | `navigate_points.py` | `0.02` |
| `FORK_UP` | `navigate_points.py` | `-0.12` |
| `Slider_128` `lower` limit (highest position) | `fork_redesigned.urdf.xacro` | `-0.12` |

To lift higher, change `FORK_UP` and the `lower` limit together, rebuild, and restart Gazebo.

## 5. Shut everything down — `kill.sh`

```bash
bash kill.sh
```

Terminates all ROS2, Gazebo, and related processes. Run this between runs (e.g. switching from SLAM Toolbox to Cartographer) to avoid leftover nodes or port conflicts. `mapping.sh` and `start.sh` call it automatically at startup, so it must stay in the same folder as them.

---

## Typical Session Example

Run these commands from `~/mybot_ws/src/mybot` after sourcing `~/mybot_ws/install/setup.bash` as shown in the Quick Start Tutorial.

```bash
bash verify.sh                 # sanity check

bash mapping.sh                # choose 1 / 2
# ... drive robot around, then Ctrl+C when mapping done ...
ros2 run mybot_slam save_map.py
# Enter map name: warehouse

bash kill.sh                   # clean up before navigation

bash start.sh warehouse        # navigation with the forklift and warehouse map
# In RViz: 2D Pose Estimate -> Nav2 Goal
# If localization fails, run in another terminal: bash debug_amcl.sh

bash kill.sh                   # clean up when finished
```

---

# 🏗️ Forklift Simulation

There are two ways to run the forklift:

- `fork_gazebo.launch.py` — simulation and teleop only (described below).
- `bash mapping.sh` / `bash start.sh warehouse` — the full SLAM and Nav2 workflows with the forklift URDF and the selected map.

The forklift AMR has its own Gazebo launch file, `fork_gazebo.launch.py`. It starts Gazebo with the chosen world, publishes the robot description, spawns the robot as `fork_robot`, starts the `/scan` laser filter and ultrasonic nodes, and spawns `joint_state_broadcaster` and `fork_position_controller` after a short delay.

> The launch file still tries to spawn `diff_drive_controller`. A `fork_diff_drive_spawner` failure is expected, because the Gazebo plugin drives the wheels. The scripts start it with its default arguments.

```bash
cd ~/mybot_ws
source install/setup.bash
ros2 launch mybot_gazebo fork_gazebo.launch.py
```

## Launch arguments

| Argument | Default | Description |
|---|---|---|
| `world_name` | `no_roof_small_warehouse.world` | Any file in `mybot_gazebo/worlds` |
| `xacro_name` | `fork_redesigned.urdf.xacro` | Any robot xacro in `mybot_description/urdf` |
| `x_pose` | `0.0` | Spawn x position (m) |
| `y_pose` | `0.0` | Spawn y position (m) |
| `yaw_pose` | `0.0` | Spawn heading (rad) |
| `use_camera` | `true` | Enables the RGB camera on the fork-bottom crossbar; set `false` for lower-overhead headless navigation |

## Worlds

| World | Notes |
|---|---|
| `no_roof_small_warehouse.world` | Default world; AWS RoboMaker small warehouse without the roof (better view in `gzclient`) |
| `small_warehouse.world` | Same AWS RoboMaker warehouse with roof |
| `hospital.world` | Hospital environment |
| `room.world` | Simple room |

Example — forklift in the roofless warehouse, with a custom spawn pose:

```bash
ros2 launch mybot_gazebo fork_gazebo.launch.py \
  world_name:=no_roof_small_warehouse.world \
  x_pose:=<x> y_pose:=<y> yaw_pose:=<yaw>
```

If the robot spawns inside a shelf, choose a different `x_pose` / `y_pose` until it sits in an aisle. Use a map created from the same world before running Nav2. The repository includes several saved maps, but map names alone do not guarantee that the map matches the world currently selected in Gazebo.

## Drive it

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Notes

- The launch file sets `GAZEBO_MODEL_PATH` and `GAZEBO_RESOURCE_PATH` itself, so no manual `export` is needed. Use `fork_gazebo.launch.py` for the supported forklift simulation. The separate `gazebo.launch.py` file still points to the removed `mybot.urdf.xacro`; do not use it unless that launch file is updated or removed.
- Warehouse model files must use `model://<name>/...` mesh paths. A `file://models/...` path will not resolve and the mesh will not load.
- Meshes are loaded from `mybot_description/meshes` through `package://mybot_description/meshes`.
- The selected xacro controls whether the RGB camera is included (`use_camera:=true` by default); set `use_camera:=false` for a lower-overhead headless run.
- The fork position controller is launched by `fork_gazebo.launch.py`; see step 4 for the lift commands.

---

# 🧭 Forklift Nav2 Tuning

The forklift uses its own parameter set in `mybot_navigation/config/nav2_params.yaml`, tuned for warehouse aisles of 0.85 m to 1.2 m.

| Item | Setting |
|---|---|
| Footprint | `[[0.12, 0.3088], [0.12, -0.3088], [-0.90, -0.3088], [-0.90, 0.3088]]` — approximately 0.62 m wide and 1.02 m long; the half-width matches the outside edge of the drive wheels |
| Footprint padding | `0.0` in both costmaps |
| Global planner | `GridBased` = `SmacPlanner2D`; Smac 2D uses a 2D grid motion model with axis/45° path segments and mild in-planner smoothing. `cost_travel_multiplier: 4.0` biases the path toward aisle centres |
| Primary local controller | `FollowPath` = Regulated Pure Pursuit (RPP), with rotate-to-heading enabled and reversing disabled |
| RPP | `desired_linear_vel: 0.18`, lookahead `0.40 m` (range `0.25–0.65 m`), collision checking enabled with a `0.30 s` time horizon, and cost-regulated speed reduction |
| MPPI alternate | DiffDrive model, `vx_max: 0.28`, `vx_min: -0.10`, `wz_max: 0.50`, `batch_size: 400`, `time_steps: 30`; configured in Nav2 but not selected by the active behavior tree |
| DWB alternate | Configured as another controller plugin; not selected by the active behavior tree |
| Controller rate | `10 Hz` |
| Velocity smoother | `max_velocity: [0.28, 0.0, 0.80]`, `min_velocity: [-0.12, 0.0, -0.80]`, `OPEN_LOOP` feedback |
| Progress checker | `PoseProgressChecker`: `0.015 m` movement **or** `0.20 rad` angular movement counts as progress; `movement_time_allowance: 180.0 s` |
| Goal checker | `xy_goal_tolerance: 0.15 m`, `yaw_goal_tolerance: 3.14 rad` (final heading is effectively unrestricted) |
| Local costmap | `4 m × 4 m` rolling window, `0.05 m` resolution, voxel + ultrasonic range + inflation layers; `inflation_radius: 0.14 m`, `cost_scaling_factor: 3.0` |
| Global costmap | Static map + LiDAR obstacle + inflation layers; ultrasonics are local-costmap only; inflation values match the local costmap |
| Odometry | `/odometry/filtered` (EKF-fused), including the controller server and velocity smoother |
| Scan topic | `/scan_filtered` for AMCL and both costmaps |
| AMCL | Odometry alphas `0.05`, `z_hit: 0.7`, `z_rand: 0.2`, `recovery_alpha_fast: 0.0`, `recovery_alpha_slow: 0.0` |

## Behavior tree

The active navigation tree is `navigate_static_replan_w_recovery.xml`. The launch file rewrites the `__MYBOT_BT_XML__` placeholder in `nav2_params.yaml` with the installed path to this XML. Its recovery strategy is deliberately simple: follow the planned path with RPP; if following fails, clear the local costmap and compute a new path. It does **not** call MPPI or DWB, and it does not use `BackUp`, `Spin`, or `Wait` recovery actions.

1. Compute a path once with `GridBased` (Smac 2D).
2. Follow the path with RPP (`controller_id="FollowPath"`).
3. If `FollowPath` fails, clear the local costmap and replan with `GridBased`, then resume following.
4. A new goal interrupts the current sequence through `GoalUpdatedController` / `GoalUpdated`.

```xml
<root main_tree_to_execute="MainTree">
  <BehaviorTree ID="MainTree">
    <RecoveryNode number_of_retries="999999" name="NavigateUntilGoalReplaced">
      <Sequence name="PlanOnceThenFollow">
        <ComputePathToPose goal="{goal}" path="{path}" planner_id="GridBased"/>
        <GoalUpdatedController>
          <RecoveryNode number_of_retries="999999" name="KeepFollowing">
            <FollowPath path="{path}" controller_id="FollowPath" goal_checker_id="general_goal_checker"/>
            <Sequence name="ClearAndReplan">
              <ClearEntireCostmap name="ClearLocal" service_name="local_costmap/clear_entirely_local_costmap"/>
              <ComputePathToPose goal="{goal}" path="{path}" planner_id="GridBased"/>
            </Sequence>
          </RecoveryNode>
        </GoalUpdatedController>
      </Sequence>
      <GoalUpdated/>
    </RecoveryNode>
  </BehaviorTree>
</root>
```

Notes:

- MPPI and DWB are available in `controller_server` as alternate plugins, but the active XML does not select them. To use either one, change the `controller_id` in the tree or add an explicit fallback branch.
- The large retry counts keep the navigation tree running until a new goal is received; they are not a substitute for checking repeated controller failures.
- Edit the source XML and rebuild (or use `--symlink-install`) so the launch file loads the updated file from the package share directory.

## Reversing and rotation

The forklift turns in place towards its path and drives forward:

```yaml
FollowPath:
  use_rotate_to_heading: true
  allow_reversing: false
```

`allow_reversing` and `use_rotate_to_heading` are mutually exclusive in RPP on Humble. A turn in place sweeps the 0.90 m rear, so it needs open floor and may not fit in a 0.85–1.2 m aisle. Reversing onto the pallet is done by `pallet_dock.py`, not by Nav2.

MPPI and DWB are not selected by the active tree.

## Inflation and footprint checking

The inflation is deliberately small so 0.85 m aisles stay open for the 0.62 m wide footprint: `inflation_radius: 0.14` and `cost_scaling_factor: 3.0` in both costmaps. The radius must be at least the inscribed radius of the footprint. Together with `cost_travel_multiplier: 4.0` in Smac, the path stays near the aisle center.

MPPI's `ObstaclesCritic` uses its own `inflation_radius: 0.10` and `cost_scaling_factor: 2.5`. If MPPI logs "Inflation layer either not found or inflation is not set sufficiently for optimized non-circular collision checking" when MPPI is explicitly selected, raise the inflation radius in the costmaps and in the critic together. Collision checking then falls back to a much slower path and the controller misses its rate.

## Narrow gaps and keepout zones (optional)

Keepout filters are not enabled in the current parameter file. The planner only treats a gap as blocked if the footprint would touch inscribed or lethal cells. A gap wider than the footprint plus padding is therefore planned through, whatever the inflation cost. Two ways to prevent that:

1. **Keepout zone (recommended for a specific gap).** Paint the gap black on a copy of the map image, save it as a mask yaml, and enable the Nav2 keepout filter. Other aisles keep working.

   ```yaml
   local_costmap:
     local_costmap:
       ros__parameters:
         filters: ["keepout_filter"]
         keepout_filter:
           plugin: "nav2_costmap_2d::KeepoutFilter"
           enabled: True
           filter_info_topic: "/costmap_filter_info"
   # repeat for global_costmap, then run a filter mask server
   # (nav2_map_server) and costmap_filter_info_server, and add both
   # to a lifecycle manager with autostart: true
   ```

2. **Larger footprint padding.** Raising `footprint_padding` makes every gap narrower than the padded width unusable, which can also block real aisles.

Leave a margin of about 0.3 m around the gap entrance in the keepout mask so the robot stops before its nose reaches the inflation zone.

---

# 🩺 Troubleshooting

## No `map` or `odom` frame

Run `ros2 run tf2_tools view_frames` and open the result.

- **Only static frames, with `base_footprint` as the root:** every edge comes from `default_authority` at 10000 Hz (static TF), there is no `odom → base_footprint`, and the wheel links are missing. That means no `/joint_states` and no odometry TF, so Gazebo is not running properly, the robot did not spawn, or the controllers did not start. `map → odom` is published by AMCL or SLAM, and both need `odom → base_footprint` and `/scan` first.
- Check each step in order:

  ```bash
  ros2 topic echo /clock --once
  ros2 topic hz /joint_states
  ros2 topic hz /scan
  ros2 run tf2_ros tf2_echo odom base_footprint
  ps aux | grep -E "gzserver|gzclient"
  grep -inE "error|died|failed|spawn" logs/logN/gazebo.log | head -30
  ```

  Look for `process has died`, a failed spawn, or a plugin or controller that did not load (`diff_drive_controller`, `joint_state_broadcaster`).
- **`odom` exists but `map` does not (navigation):** check `ros2 lifecycle get /map_server` and `/amcl` (both must be `active`) and inspect `navigation.log`. The map comes from the `map:=` argument in `start.sh`, because `yaml_filename` is empty in the params. `navigation.launch.py` enables automatic initial-pose publication by default (`auto_initial_pose:=true`, with the default pose at x=0, y=0, yaw=0); use RViz **2D Pose Estimate** if that pose is not correct, or pass the appropriate `initial_pose_x`, `initial_pose_y`, and `initial_pose_yaw` launch arguments. 
- `start.sh` waits only 10 seconds between Gazebo and Nav2. On a slow machine, raise the `sleep 10` so the robot has spawned before Nav2 starts.

## Fast DDS shared-memory warning

```text
[RTPS_TRANSPORT_SHM Error] Failed init_port fastrtps_port7425: open_and_lock_file failed
```

This is a stale lock file in `/dev/shm`, usually left by a ROS process that was force-killed. DDS falls back to UDP, so it is normally harmless. To clear it, stop all ROS processes first, then:

```bash
rm -f /dev/shm/fastrtps* /dev/shm/sem.fastrtps*
ros2 daemon stop && ros2 daemon start
```

If the warning keeps returning, disable the shared-memory transport with a Fast DDS profile that allows UDP only, and point `FASTRTPS_DEFAULT_PROFILES_FILE` at it in every terminal. Also check `echo $ROS_DOMAIN_ID` in the terminal you debug from (see **ROS 2 environment** above).

## Robot rotates around one wheel or does not align after a turn

First find out whether Nav2 or the simulation is at fault. While the robot rotates:

```bash
ros2 topic echo /cmd_vel --field linear.x --once
ros2 topic echo /cmd_vel --field angular.z --once
```

- `linear.x` about `0.0` with a non-zero `angular.z` (for example `0.6` = `rotate_to_heading_angular_vel`) is a clean in-place spin. Nav2 is fine and the problem is in Gazebo.
- A non-zero `linear.x` during the turn means the controller is arcing the robot.

To test the simulation without Nav2:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"
ros2 topic echo /joint_states --field velocity
```

- Both wheel joint velocities equal in size and opposite in sign, but the robot swings wide: a caster or fork wheel is dragging. Lower its `mu1`/`mu2` to about 0.01–0.1, and keep the drive wheels at about 1.0 or higher.
- One joint velocity near zero: the diff-drive plugin is not driving that wheel. Check the joint names, axis direction, and `max_wheel_torque`.
- Both wheels move but the robot yaws less than the odometry says: wheel slip, or a wrong `wheel_separation` (should be 0.5776) or `wheel_diameter`. Also check joint damping and friction for left/right asymmetry in the URDF.

Wrong odometry makes RPP stop rotating early and also pulls AMCL into the wrong aisle.

## Robot sits still and the goal keeps being re-sent

Typical controller log:

```text
[WARN]  Control loop missed its desired rate of 10.0000Hz   (repeated)
[ERROR] Failed to make progress
[WARN]  [follow_path] [ActionServer] Aborting handle.
```

- **"Control loop missed its desired rate"**: the controller is too slow. Check CPU use with `top`, since Gazebo and Nav2 compete for CPU. For MPPI, check the inflation radius (see above), then reduce `batch_size` or `time_steps`.
- **"Failed to make progress"** comes from `progress_checker`. With `movement_time_allowance: 180.0` it reports a failure after 180 s without sufficient XY or yaw movement. It is a symptom of the stall, not the cause. The active BT then clears the local costmap and replans; it does not switch to MPPI automatically.
- **A goal behind the robot does nothing**: check `use_rotate_to_heading: true` and `allow_reversing: false` (see **Reversing and rotation**), and that there is room to turn. A stale `install/` copy of the params causes the same symptom.
- **Check the velocity command** while a goal is active:

  ```bash
  ros2 topic echo /cmd_vel --once
  ros2 topic echo /cmd_vel_nav --once   # if the velocity smoother remaps it
  ```

  All zeros means the controller outputs nothing. Non-zero values mean the command is not reaching the robot (remap or velocity smoother issue).
- **Test one controller alone**: set `controller_id` in the BT's `FollowPath` node to `MPPI` (or `DWB`) and send the same goal. If one works and the other does not, the problem is that controller's tuning.

## Robot is too close to a wall to turn or move

The forklift's footprint reaches 0.90 m behind `base_footprint`, so a spin in place sweeps a circle of about 0.95 m radius. The behavior tree has no `Spin` or `BackUp` recovery, so back the robot out yourself:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# or
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: -0.1}}"
```

Then clear stale cells:

```bash
ros2 service call /local_costmap/clear_entirely_local_costmap nav2_msgs/srv/ClearEntireCostmap {}
ros2 service call /global_costmap/clear_entirely_global_costmap nav2_msgs/srv/ClearEntireCostmap {}
```

## Useful log lines

| Message | Meaning |
|---|---|
| `Starting point in lethal space` | Planner rejected the start pose; back out and clear costmaps |
| `Optimizer fail to compute path` | MPPI found no collision-free trajectory |
| `Collision Ahead` | The controller or a behavior aborted because the swept footprint hits a cost cell |

---

# 🧠 Complete Workflow

```text
Build Workspace
       │
       ▼
Source Workspace
       │
       ▼
Run verify.sh
       │
       ▼
Run mapping.sh
       │
       ▼
Choose Mapping Method
 ├── SLAM Toolbox
 └── Cartographer
       │
       ▼
Drive the Robot
       │
       ▼
Run save_map.py
       │
       ▼
Enter Map Name
       │
       ▼
Map Saved (.pgm + .yaml)
       │
       ▼
Run kill.sh
       │
       ▼
Run start.sh <map_name>
       │
       ▼
Open RViz
       │
       ▼
2D Pose Estimate
       │
       ▼
Send Nav2 Goal
       │
       ▼
Robot Navigates Autonomously
       │
       ▼
Run kill.sh
```

---

# 🖥️ Visualizing in RViz2

## Mapping (SLAM)

While `mapping.sh` is running, RViz opens automatically with the forklift config:

```text
mybot_slam/rviz/fork_mapping.rviz
```

It shows the frames, forklift model, `/scan` and `/map`. The folder also holds `slam.rviz`; the mapping script selects `fork_mapping.rviz`.

## Navigation (Nav2)

While `start.sh` is running, RViz opens automatically with the navigation config from:

```text
mybot_navigation/rviz/nav2.rviz
```

Set the Fixed Frame to `map` and confirm `Map`, `Costmap`, `Path`, `LaserScan`, and `TF` displays are active. The navigation launch attempts to publish an initial pose automatically; adjust it with **2D Pose Estimate** if the default pose is not the robot's actual position. The config also shows the local and global costmaps and the footprint polygon (`/global_costmap/published_footprint`), which is the quickest way to see whether the robot fits a gap.

---

# 📊 ROS2 Communication

Important interfaces include:

### Velocity Command
```text
/cmd_vel
```

### LiDAR / Scan
```text
/scan
/scan_filtered      (forklift launch, from the laser filter chain)
```

### Ultrasonic range sensors (forklift, local costmap)
```text
/ultrasonic_front_left   /ultrasonic_front_right
/ultrasonic_rear_left    /ultrasonic_rear_right
/ultrasonic_side_left    /ultrasonic_side_right
```

### Odometry / TF
```text
/odom
/odometry/filtered  (EKF output, used by Nav2)
odom → base_footprint (diff-drive odometry)
```

The EKF publishes the filtered odometry used by Nav2.

### Other topics (forklift)
```text
/joint_states
/imu
```

To inspect available topics:

```bash
ros2 topic list
```

To inspect the TF tree:

```bash
ros2 run tf2_tools view_frames
```

---

# 📁 Utility Scripts Reference

| Script | Purpose |
|---|---|
| `verify.sh` | Verifies the ROS 2 environment, required packages, built workspace, scripts, and saved maps |
| `mapping.sh` | Launches the forklift mapping workflow with a SLAM backend selection menu, RViz and teleop |
| `start.sh [map]` | Starts forklift navigation with an optional saved map name or path, e.g. `bash start.sh warehouse`; with no argument it asks for a map (Enter = default) |
| `split_node_logs.py` | Used by `start.sh` to split the launch output into one log file per node |
| `debug_amcl.sh` | AMCL localization debugging: node lifecycle state, initial pose publish, `/amcl_pose`, and `map → odom` TF checks |
| `kill.sh` | Terminates all running ROS2, Gazebo, and related processes; called by `mapping.sh` and `start.sh` |
| `save_map.py` | Interactive script to save the current map (prompts for name) |
| `collect_clicked_points.py` | `ros2 run mybot_control collect_clicked_points.py` — save RViz points |
| `navigate_points.py` | `ros2 run mybot_control navigate_points.py` — navigation and pallet menu |
| `pallet_dock.py` | `ros2 run mybot_control pallet_dock.py` — AprilTag reverse docking |
| `reverse_to_apriltag.py` | Earlier docking controller, not used by the menu |
| `add_fork_collision.py` | One-time URDF edit, already applied; no need to run it |

---

# 💾 Maps & Logs

Generated maps:

```text
mybot_slam/maps/
├── hospital.yaml / .pgm
├── new-warehouse.yaml / .pgm
├── warehouse.yaml / .pgm
├── warehouse2.yaml / .pgm
├── warehouse_cartographer.yaml / .pgm
└── warehouse_new_slam.yaml / .pgm
```

New maps are saved here by `save_map.py` (for example `warehouse.yaml` / `.pgm` after mapping the warehouse world). A keepout mask, if used, is a separate image and yaml saved alongside the map.

Logs: each run of `mapping.sh` or `start.sh` creates a new numbered folder.

```text
logs/
└── log1/
    ├── gazebo.log          # combined Gazebo launch output
    ├── navigation.log      # combined Nav2 launch output (start.sh)
    ├── slam.log / cartographer.log / rviz.log   # mapping.sh
    ├── ros/                # ROS 2 per-node log directory (ROS_LOG_DIR)
    ├── gazebo/             # one log file per Gazebo-side node
    └── navigation/         # one log file per Nav2 node
```

---

# 📁 Recommended Git Ignore

```gitignore
# ROS2
build/
install/
log/

# Python
__pycache__/
*.pyc

# Backups
*.bak
*.backup

# IDE
.vscode/
.idea/

# OS
.DS_Store
```

---

# 📸 Results

The system is designed to demonstrate:

- ✅ Comparative SLAM study across two backends
- ✅ Real-time LiDAR mapping
- ✅ Nav2 navigation with Smac 2D and Regulated Pure Pursuit, using a custom clear-costmap-and-replan behavior tree
- ✅ AprilTag pallet docking and fork lift in simulation
- ✅ EKF-based sensor fusion
- ✅ Saved occupancy-grid maps
- ✅ One-command mapping/navigation/cleanup workflow
- ✅ Forklift AMR simulation in hospital and warehouse worlds

Add project screenshots here:

```text
docs/
├── mapping.png
├── navigation.png
└── rviz.png
```

```markdown
![SLAM Mapping](docs/mapping.png)
```

---

# 🔮 Future Improvements

- Dynamic obstacle avoidance
- Per-goal planner auto-selection
- Keepout-zone masks generated per world
- Optional MPPI / DWB controller fallback branch in the behavior tree (the plugins are configured but not selected by the active tree)
- Turning exactly about the drive axle, and simple body collision shapes
- Isaac ROS perception integration
- YOLOv8-based object detection node
- Improved TF tree stability across SLAM backends
- Running pallet handling on real hardware
- Additional map and world presets for repeatable warehouse navigation tests

---

# 🎯 Potential Applications

- 🏥 Hospital logistics simulation
- 🏭 Warehouse and forklift automation simulation
- 🏢 Indoor service robots
- 🔍 SLAM algorithm benchmarking
- 🚨 Surveillance simulation

---

# 👨‍💻 Author

**N N Rajagopal**

ROS2 | Autonomous Mobile Robots | SLAM | Navigation

Portfolio: rajagopal95.github.io/Portfolio

---

# 📜 License

This project is intended for educational, research, and autonomous mobile robot development using ROS2.

## Third-party content

The warehouse models in `mybot_gazebo/models` (`aws_robomaker_warehouse_*`) come from the AWS RoboMaker Small Warehouse World, released under the MIT-0 license. Their mesh paths were changed from `file://models/...` to `model://...` so they load from this package.
