# Nav2 Humble Server Breakdown

All servers are started one by one in `launch/nav2.launch.py`. Every server is a lifecycle node.

| Node                         | Config file(s)                           | Package                  |
|------------------------------|------------------------------------------|--------------------------|
| planner_server               | global_planner.yaml + costmaps.yaml      | nav2_planner             |
| controller_server            | local_planner.yaml + costmaps.yaml       | nav2_controller          |
| behavior_server              | behavior_server.yaml                     | nav2_behaviors           |
| bt_navigator                 | bt_navigator.yaml (+ tree paths in launch) | nav2_bt_navigator      |
| velocity_smoother            | velocity_smoother.yaml                   | nav2_velocity_smoother   |
| collision_monitor            | collision_monitor.yaml                   | nav2_collision_monitor   |
| lifecycle_manager_navigation | inline in the launch file                | nav2_lifecycle_manager   |

## How the pieces talk to each other

```
   RViz "2D Goal Pose" (/goal_pose)                 action client
                                                    (/navigate_to_pose, /navigate_through_poses)
                   |                                                     |
                   +--------------------------+--------------------------+
                                              |
                                              v
   +-----------------------------------------------------------------------------------+
   |  bt_navigator                                                                     |
   |  Ticks behavior_trees/*.xml every 10 ms. It plans and drives nothing itself:      |
   |  each BT leaf is a client of one server below. {path} from the planner is         |
   |  stored on the BT blackboard and handed to the controller.                        |
   +-----------------------------------------------------------------------------------+
              |                              |                              |
         PLAN |                        DRIVE |                      RECOVER |
              | compute_path_to_pose         | follow_path                  | spin / backup /
              | compute_path_through_poses   |                              | wait
              v                              v                              v
   +---------------------+        +---------------------+        +---------------------+
   |    planner_server   |        |  controller_server  |        |   behavior_server   |
   |                     |        |                     |        |                     |
   |    global_costmap   |        |    local_costmap    |        |  checks collisions  |
   |     (frame: map)    |        |    (frame: odom)    |        |   on local_costmap  |
   +---------------------+        +---------------------+        +---------------------+
         ^         ^                    ^         |                         |
         |         |                    |         |                         |
       /map   /scan_filtered      /scan_filtered  +----------+--------------+
                                  /odometry/filtered         |  /cmd_vel_nav
                                                             v
                                                  +---------------------+
                                                  |  velocity_smoother  | caps speed + accel
                                                  +---------------------+
                                                             |  /cmd_vel_smoothed
                                                             v
                                                  +---------------------+
                            /scan_filtered  --->  |  collision_monitor  | slows / stops if
                                                  +---------------------+ something is close
                                                             |  /cmd_vel
                                                             v
                                               DiffDrive (sim) / motor driver (real)
```

## 1. Lifecycle Manager

**Function:** Brings every Nav2 server up through the lifecycle states (unconfigured -> inactive -> active -> finalized(on shutdown)), keeps them healthy, and shuts them down together.

**Important details:**
- `node_names` is the bringup order. Every node is **configured** in list order, then every node is **activated** in list order. Shutdown/reset runs in reverse order. 
  `bt_navigator` comes after the servers it calls because on activate it loads the tree and waits for those action servers (`wait_for_service_timeout`).
- A name missing from `node_names` means that node is never activated. It stays alive but does nothing, so Nav2 quietly fails (for example, no `velocity_smoother` 
  means nothing ever reaches `/cmd_vel`). A name in the list with no matching node means bringup hangs or fails.
- `autostart` (launch arg, default true) runs startup immediately. With false, it waits for a `manage_nodes` call.
- **Bonds**: a bond is created with each node when it activates. Each node sends a heartbeat every bond_heartbeat_period seconds. If a node's heartbeats stop for longer than `bond_timeout` (default 4.0 s, not set here), the manager does a hard reset and brings all nodes down, which stops the robot. With `attempt_respawn_reconnection` (default true), it keeps retrying startup for up to `bond_respawn_max_duration` (default 10 s) in case the node is restarted.

## 2. Behaviour Tree (bt) Navigator

**Function:** The "brain" of Nav2. It accepts navigation goals and runs a behavior tree (BT) per goal. The BT decides when to plan, when to follow, and which recovery to run. 
The BT itself does no planning or driving: each BT leaf (ComputePathToPose, FollowPath, Spin...) is a client that calls one of the other servers.

**Important details:**
- There are two navigators, each with its own tree:
  - navigate_to_pose -> behavior_trees/navigate_to_pose.xml drives to one pose and stops there, triggered by the /navigate_to_pose action
  - navigate_through_poses -> behavior_trees/navigate_through_poses.xml drives one continuous path through several poses in order, without stopping at each one (waypoints). Only the last pose is the real goal and triggered by the /navigate_through_poses action

## 3. Global Planner

**Function:** Given the robot's pose and a goal, it finds a collision-free path across the whole map on the **global costmap**. It is called by the BT on demand (1 Hz while driving to a pose) 
and does not run on its own loop.

**Important details:**
- SmacPlanner2D checks only the **centre cell** of the robot against the inflated cost, not the full footprint. It relies on the inflation layer to keep the body clear. 
  Our padded footprint has an inscribed radius of ~0.29 m and a circumscribed radius of ~0.49 m, so `inflation_radius: 0.55` is deliberately larger than the circumscribed radius.
  In very narrow gaps the planner may still route where a corner would clip. The controller's collision check catches that.
- Global costmap runs as sub-node inside the planner_server

## 4. Local Planner

**Function:** The "local planner". It follows the path from the planner by computing a velocity command at `controller_frequency` (20 Hz) from the robot's current 
pose and speed and the **local costmap**. It also decides when the goal is reached (goal checker) and whether the robot is stuck (progress checker).

**Important details:**
- Local costmap runs as sub-node inside the controller_server
- To add a future depth camera, add a voxel_layer here
- Speed and acceleration limits in local_planner must agree with behavior_server and velocity_smoother in nav2.yaml.

**Controller options:**
- **RPP** (`nav2_regulated_pure_pursuit_controller`): chase a "carrot" point on the path a lookahead distance ahead, steer along the arc that reaches it. Simple, predictable, few
  parameters, good for diff drive in structured spaces. It follows the global path closely and does **not** plan around
  new obstacles: it slows or stops and relies on replanning and recoveries. Best for a tall robot where smooth, predictable motion matters more than agility.
- **DWB** (`dwb_core::DWBLocalPlanner`): the ROS 1 DWA successor. Samples many (vx, vtheta) velocity pairs, simulates each trajectory a short time ahead and scores 
  them with "critics" (path align, goal align, obstacle, oscillation...). Can steer around obstacles locally. Many parameters and critic weights to tune, and can oscillate if tuned badly.
- **MPPI** (`nav2_mppi_controller::MPPIController`): Model Predictive Path Integral. Samples thousands of noisy control sequences over a horizon, scores them with critics, 
  and takes a weighted average. Smoothest and most capable of avoiding dynamic obstacles, with acceleration-aware motion models (DiffDrive/Omni/Ackermann). Higher CPU cost
  and more tuning. A good upgrade path if RPP's stop-and-wait behaviour becomes too limiting.

## 5. Behaviour Server

**Function:** Hosts the recovery behaviors the BT runs when the robot is stuck. Each loaded plugin becomes its own action server, named after its entry in `behavior_plugins`. 
It drives the robot directly (open-loop, not following a path).

**Loaded behaviors:**
- `spin` (Spin): rotate in place by. Sweeps the lidar over its blind sides and refreshes the costmap.
- `backup` (BackUp): drive straight backwards. Slow because the rear lidar view is only a narrow +-23 deg cone, so most of the rear is known only from the costmap.
- `wait` (Wait): do nothing e.g. a person walking past.

**Important details:**
- Distances, speeds and durations come **per call from the BT XML**. The YAML only holds shared limits.
- **MUST AGREE** with controller_server and velocity_smoother on the speed/accel limits. BackUp needs a negative x in the smoother's `min_velocity` (-0.3), or the smoother clamps it to 0 and the backup never moves.
- The behavior plugin names (`spin`, `backup`, `wait`) are the action names the BT's Spin/BackUp/Wait leaves call by default. Renaming them breaks the tree.

## 6. Velocity Smoother

**Function:** Takes the "jerky" commands from the controller and the behaviors and limits velocity and acceleration so the robot doesn't tip.

**Important details:**
- feedback: OPEN_LOOP: the "current velocity" is the last command the smoother sent, not measured odometry. CLOSED_LOOP would use `/odometry/filtered` (`odom_topic` / `odom_duration` only matter then).
- **Caveat with OPEN_LOOP + collision_monitor:** the collision monitor scales or stops the command *after* the smoother. The smoother doesn't know this, so when an obstacle leaves a slowdown zone, the speed jumps straight back up to the smoother's output without the accel limit. Keep this in mind for tipping. CLOSED_LOOP would ramp from the real speed instead.

## 7. collision_monitor (nav2_collision_monitor), collision_monitor.yaml

**Function:** The last safety layer before the wheels. It checks every command against raw sensor data (not the costmap, so it is independent of the costmap's update rate and of the ghosts it may contain) using 2D zones around the robot, and slows or stops the command if something is in or about to enter a zone. It is not an action server. It only filters the velocity stream.

**Important details:**
- MUST MATCH: the `FootprintApproach` points = costmap `footprint` (robot outline from neos_desc). Update them together.

## 8. Costmaps

**What it is:** A 2D grid laid over the world. Each cell holds a cost that says how bad it is for the centre of the robot to be there:

| Cost      | Meaning |
|-----------|---------|
| 0         | Free |
| 1 - 252   | Near an obstacle. The closer, the higher (set by the inflation layer) |
| 253       | Inscribed: with the robot's centre here, the footprint is certainly touching something |
| 254       | Lethal: an obstacle is in this cell |
| 255       | Unknown: never seen (only kept when `track_unknown_space: true`) |

The planner and controller only look up cell costs. They never see the lidar or the map directly.

**How it's built:** It's built from layers in the order of `plugins`. Each layer writes its own marks onto the same grid, and later layers build on what earlier ones wrote:
1. **static_layer**: copies the walls from SLAM's `/map` (global costmap only).
2. **obstacle_layer**: adds what `/scan_filtered` sees now. Where a beam hits, the cell is marked lethal (`marking`). Cells a beam passes through are cleared back to free. That's how a person who walked away disappears. Anything no beam passes over again stays marked (a "ghost").
3. **inflation_layer**: spreads cost outward from every lethal cell up to `inflation_radius` (0.55 m), falling off by `cost_scaling_factor`. This is what keeps paths away from walls.

**The two costmaps:**
|                | global_costmap (in planner_server)       | local_costmap (in controller_server)               |
|----------------|------------------------------------------|----------------------------------------------------|
| Layers         | static + obstacle + inflation            | obstacle + inflation (no map)                      |
| Frame          | `map`                                    | `odom` (smooth, doesn't jump when SLAM corrects)   |
| Size           | whole map, fixed                         | 3 x 3 m window that moves with the robot (`rolling_window`) |
| Update rate    | 1 Hz                                     | 5 Hz, to keep up with moving obstacles             |
| Unknown space  | kept as unknown                          | treated as free                                    |
| Used for       | planning the whole route                 | following the path and dodging what's close now    |