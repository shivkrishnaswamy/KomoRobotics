# Nav2 configuration (ROS 2 Humble)

Velocity command chain (remapped in the launch file):
  controller_server, behavior_server -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel_smoothed -> collision_monitor -> /cmd_vel

Robot geometry used below (from neos_desc, base_link = centre of the body's bottom face, on the wheel axis):
  front = +0.30 m (camera front face at 0.293), back = -0.27 m, sides = +-0.35 m (outer face of the drive wheels)
  If the body or wheels change in neos_core, update every `footprint` / `points` below.

Speed limits: the Gazebo DiffDrive caps are 1.0 m/s, 2.0 rad/s, 1.0 m/s^2, 3.0 rad/s^2. Nav2 stays well under them
(0.5 m/s, 1.0 rad/s, 0.5 m/s^2) because the robot is ~1 m tall with a narrow wheel base and could tip.
controller_server, behavior_server and velocity_smoother must agree with each other.

briefly detail the different config options available in each yaml
Other config files (each top-level key is still the node name):
  bt_navigator.yaml   -> bt_navigator
  global_planner.yaml -> planner_server     (the global costmap runs inside it, configured in costmaps.yaml)
  local_planner.yaml  -> controller_server  (the local costmap runs inside it, configured in costmaps.yaml)
  costmaps.yaml       -> global_costmap + local_costmap
This file holds the rest: behavior_server, velocity_smoother, collision_monitor.

Speed and acceleration limits in local_planner must agree with behavior_server and velocity_smoother in nav2.yaml.

Add details about the controller types MPPi and DWB and RPP in readme

MUST MATCH between the two costmaps: footprint and footprint_padding (same robot).
SHOULD MATCH: inflation cost_scaling_factor (the LOCAL one must equal RPP's inflation_cost_scaling_factor in
  local_planner.yaml), inflation_radius (global >= local >= RPP's cost_scaling_dist), sensor topic.

To add the depth camera later: add a voxel_layer (plugin "nav2_costmap_2d::VoxelLayer") to the LOCAL costmap with a
/camera/points source (data_type "PointCloud2"), min_obstacle_height ~0.05, max_obstacle_height ~1.1 (robot height).
VoxelLayer takes every obstacle_layer parameter below plus: z_resolution [0.2] m, z_voxels [10] (max 16), origin_z [0.0],
unknown_threshold [15], mark_threshold [0], publish_voxel_map [false].

A costmap is a grid over the world where each cell holds a cost: 0 = free, 253 = robot would touch something,
254 = obstacle, 255 = unknown. It's built from stacked layers:
  - static_layer:    walls from SLAM's /map
  - obstacle_layer:  what /scan_filtered sees now (marks hits, clears cells the beams pass through)
  - inflation_layer: a "keep away" cost gradient around everything, so paths stay off walls


 Velocity chain (all motion goes through the smoother and the collision monitor):
 controller_server, behavior_server -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel_smoothed -> collision_monitor -> /cmd_vel

each nodes inputs and outputs

behavious server Actions the behavior tree runs when the robot is stuck (recoveries). Distances/durations are set per call in the BT XML. Each behavior checks its motion for collisions against the local costmap before and while moving.

ros2 param list /behavior_server | grep bond

What it does: the lifecycle manager keeps a "bond" with each node in node_names. Each node sends a heartbeat every bond_heartbeat_period seconds. If the heartbeats stop for longer than the lifecycle manager's bond_timeout (default 4.0 s), the manager decides the node has crashed and brings all of Nav2 down safely. That's the "stops them all if one dies" behavior.
ros2 param list /behavior_server | grep bond