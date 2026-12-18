# NIDAR AirMouse — obstacle navigation implementation notes

## Included in this update

- LiDAR sector detection with invalid/max-range filtering.
- Rolling local `OccupancyGrid` with ray-traced free space, unknown cells,
  occupied endpoints and clearance inflation.
- Advisory obstacle avoidance recommendations (`HOLD`, `TURN_LEFT`,
  `TURN_RIGHT`, `PROCEED_CANDIDATE`); no motor output.
- A*, Dijkstra, Theta* and D* Lite grid algorithms.
- Deterministic adaptive candidate selection and path metrics.
- Independent path validation with fresh LiDAR, costmap and odometry checks.
- ROS 2 launch file and console entry points.
- ROS-to-GCS forwarding of map metadata, LiDAR obstacle points, local costmap cells, planned route,
  planner selection and safety status.
- GCS map overlays for local costmap cells, obstacle points, route and safety/planner labels.

## Verified in the source preparation environment

- Navigation algorithm tests: 12 passed.
- Modified Python source syntax compilation: passed.
- GCS JavaScript syntax checks (`node --check`): passed.
- Modified ROS package XML parsing: passed.
- Python package setup metadata commands: passed.

## Not verified here

This environment does not have ROS 2 / `rclpy`, `colcon`, `slam_toolbox`, or
a running TF graph. Therefore ROS node startup, launch, topic connectivity,
TF transforms, colcon build, and live GCS end-to-end behavior have **not** been
verified. These must be checked in the project's Ubuntu 24.04 / ROS 2 Jazzy
WSL environment.

## Important runtime assumptions

- `/scan` angles are aligned with `base_link`. If the hardware publishes
  `laser_frame`, configure and use the correct TF transformation before using
  the costmap or world-projected obstacle overlay.
- `/odom` pose and twist use the expected `odom` to `base_link` convention.
- SLAM publishes `map -> odom` for global-map/GCS coordinate conversion.
- Publish `/nidar/goal` as `geometry_msgs/PoseStamped` in the same frame as
  `/nidar/local_costmap` (normally `odom`).
- Unknown cells and inflated cost cells are treated as blocked.
- The navigation stack publishes paths and safety state only. It does not
  control a real drone.

## Build and run on the user's WSL machine

```bash
cd ~/NIDAR-AirMouse-Mission-2/ros2_ws
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --packages-up-to nidar_navigation nidar_gcs_bridge nidar_lidar
source install/setup.bash
```

Start the existing virtual LiDAR/odometry simulator in terminal 1:

```bash
ros2 run nidar_lidar virtual_x2_simulator
```

Start SLAM in terminal 2:

```bash
ros2 launch nidar_mapping nidar_slam.launch.py
```

Start obstacle navigation in terminal 3:

```bash
ros2 launch nidar_navigation nidar_obstacle_navigation.launch.py
```

Start the ROS/GCS bridge in terminal 4:

```bash
ros2 run nidar_gcs_bridge bridge
```

Start the existing GCS from its directory in terminal 5:

```bash
cd ~/NIDAR-AirMouse-Mission-2/gcs
npm install
npm start
```

Set a goal in the `odom` frame (example coordinates only; choose a goal inside
the current local costmap and away from occupied/unknown cells):

```bash
ros2 topic pub --once /nidar/goal geometry_msgs/msg/PoseStamped \
"{header: {frame_id: odom}, pose: {position: {x: 5.0, y: 3.0}, orientation: {w: 1.0}}}"
```

Inspect runtime topics:

```bash
ros2 topic list | grep -E 'scan|odom|map|nidar'
ros2 topic echo /nidar/obstacles
ros2 topic echo /nidar/planner/status
ros2 topic echo /nidar/safety_status
ros2 topic echo /nidar/path_valid
```

Do not connect a real flight controller or arm a vehicle as part of these tests.
