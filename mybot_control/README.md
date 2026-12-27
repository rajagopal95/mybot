# mybot_control

This ROS 2 package saves named RViz points to `points.yaml`, sends those goals to
Nav2 from a terminal menu, and provides a guarded AprilTag reverse-docking
controller.

## 1. Build

```bash
cd ~/mybot_ws
colcon build --packages-select mybot_control
source install/setup.bash
```

Start your Gazebo, localization, and Nav2 launch files first. The collector
expects RViz to publish `geometry_msgs/msg/PointStamped` on `/clicked_point`.

## 2. Collect map locations

Start one collection session. Drive or navigate the robot to each desired area.
In RViz choose **Publish Point**, click the location, then type its name in the
terminal. The collector writes the clicked `x/y` position and the robot's
current heading to `points.yaml` and remains ready for the next location.

```bash
ros2 run mybot_control collect_clicked_points.py
```

Valid names are `dock`, `load station`, `sub point`, and `unload point`.
Press Enter without a name to discard a click, or Ctrl-C when you have saved
all locations.

To choose another file, supply `-p yaml_file:=/absolute/path/points.yaml` to
both collector and navigator. Set RViz's Fixed Frame to `map` before clicking.
For a reverse dock, save `dock` as the safe staging location in front of the
pallet/tag rather than the final contact location.

## 3. Navigate from the terminal

```bash
ros2 run mybot_control navigate_points.py
```

The prompt accepts `dock`, `load station`, `sub point`, `unload point`, or
`all`. `all` visits saved points in this order: dock → load station → sub point
→ unload point. It also accepts `reload` after editing `points.yaml`, and
`quit`.

## 4. Reverse dock with an AprilTag

The controller detects the tag directly from `/camera/image_raw` with the
calibration supplied by `/camera/camera_info`; no separate AprilTag detector is
needed. Print an AprilTag from the OpenCV `DICT_APRILTAG_36h11` family and place
it on the rear-facing pallet/docking target. Then run:

```bash
ros2 run mybot_control reverse_to_apriltag.py --ros-args \
  -p tag_id:=0 -p tag_size:=0.16 -p target_distance:=0.45
```

The controller is deliberately fail-safe: it publishes zero velocity until the
requested tag is visible, and stops within 0.5 seconds when the tag disappears.
It reverses at 0.10 m/s maximum and stops once the tag's camera-forward
distance reaches `target_distance + distance_tolerance`. Tune `steering_gain`
only in an open area; camera mounting direction can change the needed steering
sign. Set `tag_family` if your printed tag uses another OpenCV AprilTag family.
The `tag_size` is the physical black-square side length in metres. Press Ctrl-C
at any time to stop.

`reverse_to_apriltag.py` and Nav2 must not command the base at the same time.
Wait for Nav2 to finish the `dock` staging goal before starting the reverse
controller.
