# The Test Sim

A minimal vessel simulator, enough to exercise the whole stack without hardware or Gazebo.

Two nodes: one integrates vessel dynamics and emits GNSS and IMU, the other raycasts a lidar against polygon obstacles. Both are a few hundred lines of Python and start instantly, which is the point. Testing a helm does not need buoyancy, hull meshes or a physics engine, it needs a vessel that responds to `/cmd_vel` slowly and gets pushed around by things it cannot control.

Currently hardcoded to a diff drive ASV (e.g. BlueBoat), TODO actual parametrization of vehicle dynamics.

Only `/gnss/fix` and `/imu/data` come out. Something has to fuse those into the `planning_frame` to `robot_frame` transform that every node in the stack looks up, as it would on the real vehicle.

## Obstacles

`sim_obstacles_node.py` raycasts against static polygons and moving boats, and publishes three LaserScans matching what `ewasr_panoptic_ros` and the lidar filter feed the obstacle package: `/panoptic/scan_static` and `/panoptic/scan_dynamic` are clean returns inside the camera's field of view, split by whether they hit a polygon or a boat, and `/scan_filtered` is the full 360° scan. Only the filtered stream carries gaussian range noise at `noise_sigma`, random dropouts at `dropout_probability` and spurious returns at `speckle_rate`, which is what makes the verified and unreliable split do any work. A pipeline that only ever sees clean scans will never demonstrate that it can tell chop from a buoy.

The field of view is set in `robot_frame`, so it does not depend on how the lidar is mounted: `fov_center` is its direction and `fov_width` its total width, both in radians, and it may wrap past astern for wide multi-camera setups. `sim.launch` passes both through as arguments.

To reproduce YOLO losing an object for a frame, each boat's returns are reported as static instead of dynamic with `flicker_probability` per scan.

Polygons can be set as a rosparam at launch:

```xml
<rosparam param="polygons">[[[30.0, -10.0], [40.0, -10.0], [40.0, 10.0], [30.0, 10.0]]]</rosparam>
```

or added and removed at runtime through Vizanti by publishing a Polygon to `/sim/add_obstacle_polygon`.

Runtime addition is how the appearing-obstacle scenarios are built: start a mission, drop a polygon onto the line, watch the evidence accumulate and the replan fire.

Moving boats are added by publishing a polygon to `/sim/add_dynamic_obstacle`. Its bounding box is the area the boat roams. Each boat is a rectangle 2 to 8 m long and 0.35 times as wide, spawned at a random point in the box with a random heading and a constant speed between 0.1 and 3 m/s. Every 5 to 20 s it picks a new heading within 90° of its current one, and once it leaves the box it heads back to the box's centre, turning at 15°/s throughout. The box is a soft limit, so fast boats overshoot it by a few metres. `/sim/clear_obstacle_polygons` removes polygons and boats alike.

## Launch

```bash
roslaunch tinyhelm_sim sim.launch
```

Arguments: `fixed_frame`, `origin_lat`, `origin_lon`, `realtime_factor`, `rate`, `fov_center`, `fov_width`. Raising `realtime_factor` runs long survey missions faster than real time, and moves the boats faster to match, though the controllers still tick at their own rates so pushing it far will change how the loops behave.

## Params

Both nodes read private params, so these go in the launch file rather than a shared yaml.

`sim_node.py`:

```yaml
base_link: base_link
imu_link: imu_link

origin_lat: 43.379296
origin_lon: 16.602522

min_linear_vel: 0.2
min_angular_vel: 0.05

# First order lag time constants
tau_lin: 0.5
tau_yaw: 0.25

rate: 30.0
realtime_factor: 1.0

# Steady water current, m/s in the local frame
current_n: 0.01
current_e: 0.0

# Wind oscillates around the base vector
wind_base_n: 0.0
wind_base_e: -0.01
wind_amp: 0.5
wind_freq: 0.01

wave_height: 1.0
wave_scale: 0.05
wave_time_scale: 0.5
octaves: 4
persistence: 0.3
lacunarity: 2.0
```

`sim_obstacles_node.py`:

```yaml
fixed_frame: local
laser_frame: laser
robot_frame: base_link

# Camera field of view in robot_frame, radians
fov_center: 0.0
fov_width: 1.7453

num_beams: 360
max_range: 50.0
min_range: 0.5
rate: 10.0

noise_sigma: 0.05
dropout_probability: 0.02

# Only applied to the unreliable stream
speckle_rate: 1.0

# Chance per scan that a boat's returns are reported as static
flicker_probability: 0.01

# Should match sim_node's, so boats move at the right speed
realtime_factor: 1.0

polygons: []
```

## Subscribed Topics

- `/cmd_vel` (Twist), the output of the stack

- `/sim/add_obstacle_polygon` (PolygonStamped)

- `/sim/add_dynamic_obstacle` (PolygonStamped), the area a new boat roams

- `/sim/clear_obstacle_polygons` (Empty), removes polygons and boats

## Published Topics

- `/gnss/fix` (NavSatFix)

- `/imu/data` (Imu)

- `/panoptic/scan_static` (LaserScan), clean returns on polygons in the camera's view

- `/panoptic/scan_dynamic` (LaserScan), clean returns on boats in the camera's view

- `/scan_filtered` (LaserScan), the loose stream, with speckle

- `/sim/obstacle_markers` (MarkerArray), latched, ground truth polygons

- `/sim/dynamic_obstacle_markers` (MarkerArray), ground truth boats, every scan