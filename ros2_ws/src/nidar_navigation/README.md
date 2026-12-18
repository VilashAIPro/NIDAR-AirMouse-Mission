# NIDAR AirMouse obstacle management and navigation

## Scope and safety boundary

This package provides LiDAR obstacle-sector detection, a rolling local occupancy
grid, advisory obstacle avoidance, grid path planning, and an independent path
validator. It is intended for software simulation and supervised development.
It does **not** publish motor or flight-controller commands.

The safety validator publishes `/nidar/path_valid` and `/nidar/safety_status`.
A false result means HOLD. A true result is only a grid/path validation result,
not a flight authorization. A separate flight-control safety case is required
before any real aircraft integration.

Thermal/heat-IR sensors are not used.

## ROS graph

| Node / executable | Subscriptions | Publications |
|---|---|---|
| `obstacle_detector` | `/scan` (`sensor_msgs/LaserScan`) | `/nidar/obstacles` (`std_msgs/String`, JSON), `/nidar/proximity_warning` (`std_msgs/Bool`) |
| `local_costmap` | `/scan`, `/odom` | `/nidar/local_costmap` (`nav_msgs/OccupancyGrid`) |
| `obstacle_avoidance` | `/nidar/obstacles` | `/nidar/avoidance/recommendation` (`std_msgs/String`, JSON) |
| `adaptive_navigation` | `/nidar/local_costmap`, `/odom`, `/nidar/goal` (`geometry_msgs/PoseStamped`) | `/nidar/planned_path` (`nav_msgs/Path`), `/nidar/planner/status` (`std_msgs/String`, JSON) |
| `safety_validator` | `/nidar/local_costmap`, `/scan`, `/odom`, `/nidar/planned_path` | `/nidar/path_valid` (`std_msgs/Bool`), `/nidar/safety_status` (`std_msgs/String`, JSON) |

## Coordinate and occupancy conventions

- Costmap frame: the `frame_id` from `/odom` (normally `odom`).
- The rolling local costmap is world-axis aligned and centered on the current
  odometry position.
- Grid data is ROS row-major: `data[y * width + x]`; row zero is the lower
  (minimum-y) row.
- Grid origin is the lower-left world coordinate; origin orientation is identity.
- Cost values: `-1` unknown, `0` free, `50..99` inflated clearance cost, `100`
  occupied obstacle.
- The planner and validator conservatively treat unknown and values >= 50 as
  blocked. No path is accepted through unexplored cells.
- `/scan` points are currently assumed to be expressed in a frame aligned with
  `base_link`. If the physical LiDAR frame is offset/rotated, publish the correct
  static/dynamic TF and add scan-to-base transformation before hardware use.

## Algorithms

`planning_core.py` is ROS-independent and includes:
- A* and Dijkstra on an 8-connected grid with diagonal corner-cut prevention.
- Theta* with line-of-sight checks.
- D* Lite with `g`, `rhs`, `km`, priority queue and changed-cell updates.
- A deterministic adaptive candidate selector that only returns collision-
  validated paths and records path length, clearance, turns and planning time.

The current ROS adaptive node runs a fresh candidate evaluation when new map,
odometry or goal data arrives. The D* Lite class supports incremental updates;
persistent D* Lite reuse across ROS map updates is a future optimization.
Mission-success learning is intentionally not enabled until there is a reliable
simulation result log and a validation dataset.

## Launch

After building and sourcing the current workspace:

```bash
ros2 launch nidar_navigation nidar_obstacle_navigation.launch.py
```

Set a goal in the same frame as the local costmap (normally `odom`):

```bash
ros2 topic pub --once /nidar/goal geometry_msgs/msg/PoseStamped \
"{header: {frame_id: odom}, pose: {position: {x: 5.0, y: 3.0}, orientation: {w: 1.0}}}"
```

The launch file does not start the LiDAR simulator, physical driver, or SLAM.
Start the appropriate sensor/simulation and odometry publishers separately.
For a SLAM run, also launch `nidar_mapping/nidar_slam.launch.py`.

## Build and test

```bash
cd ~/NIDAR-AirMouse-Mission-2/ros2_ws
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --packages-up-to nidar_navigation nidar_gcs_bridge nidar_lidar
source install/setup.bash
```

Pure algorithm tests (no ROS installation required):

```bash
python3 -m pytest src/nidar_navigation/test/test_planning_core.py -q
```

## Known limitations before real-world use

1. The local costmap currently assumes LiDAR scan axes align with `base_link`.
2. It uses odometry for scan projection; it does not compensate for motion during
   a scan or perform 3D obstacle-height classification.
3. The avoidance node emits recommendations only; it does not control velocity.
4. Planner goal and odometry must be expressed in the local costmap frame.
5. Sensor/costmap/odometry freshness is checked by the validator, but this is not
   a complete aircraft failsafe or certified collision-avoidance system.
6. Dynamic obstacles are updated as new scans arrive; velocity estimation and
   predictive tracking are not implemented.
7. The GCS overlays are telemetry visualization, not a safety interface.
8. ROS runtime, TF, colcon and end-to-end simulator tests must be run on the
   user's ROS 2 installation; they cannot be verified by the source-only test
   environment used to prepare this archive.
