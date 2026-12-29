# mybot_control

Record named points in RViz, drive to them from a terminal menu, and pick up and drop a pallet using an AprilTag.

Build:

```bash
cd ~/mybot_ws
colcon build --packages-select mybot_control
source install/setup.bash
```

With Gazebo and Nav2 running (`bash start.sh <map>`):

```bash
ros2 run mybot_control collect_clicked_points.py   # record points
ros2 run mybot_control navigate_points.py          # menu: drive, pick, lift, drop, all
ros2 run mybot_control pallet_dock.py              # docking only
```

Full instructions are in step 4 of the [main README](../README.md).
