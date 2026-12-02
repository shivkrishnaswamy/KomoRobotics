import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

# Starts Nav2: every server as its own node, plus the lifecycle manager that brings them up. Shared by the sim and the real robot.
# Needs, already running: SLAM (map -> odom and /map, from neos_slam), the EKF (odom -> base_link), the lidar crop (/scan_filtered).
# Does NOT start AMCL or map_server (nav2_bringup would): SLAM already provides the map and localization, and two
# map -> odom publishers would fight.
#
# Velocity chain (all motion goes through the smoother and the collision monitor):
#   controller_server, behavior_server -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel_smoothed -> collision_monitor -> /cmd_vel
#
# Sim: ros2 launch neos_nav nav2.launch.py use_sim_time:=true
#   Nav2 is started separately from sim.launch.py, so it doesn't get the sim's use_sim_time and needs it passed here.

def generate_launch_description():
    pkg = get_package_share_directory('neos_nav')
    nav2_config = os.path.join(pkg, 'config', 'nav2.yaml')                          # behavior_server, velocity_smoother, collision_monitor
    costmaps_config = os.path.join(pkg, 'config', 'costmaps.yaml')                  # global_costmap + local_costmap
    bt_config = os.path.join(pkg, 'config', 'bt_navigator.yaml')                    # bt_navigator's own file
    planner_config = os.path.join(pkg, 'config', 'global_planner.yaml')             # planner_server's own file (the global planner)
    controller_config = os.path.join(pkg, 'config', 'local_planner.yaml')           # controller_server's own file (the local planner)
    bt_xml = os.path.join(pkg, 'behavior_trees', 'navigate_to_pose.xml')            # Our tree for single goals
    # Nav2's default tree for a list of poses (we don't have our own yet)
    bt_through_poses_xml = os.path.join(get_package_share_directory('nav2_bt_navigator'),
                                        'behavior_trees', 'navigate_through_poses_w_replanning_and_recovery.xml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')

    # Nodes the lifecycle manager brings up, in this order (and shuts down in reverse).
    # Every name here must match a node's name= below. A missing name = that node never activates and Nav2 silently does nothing.
    # bt_navigator comes after the servers it calls
    lifecycle_nodes = [
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'velocity_smoother',
        'collision_monitor',
    ]

    # Planner server: finds a path on the global costmap (the global costmap runs inside this node)
    planner = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        # global_planner.yaml for the planner, costmaps.yaml for the global costmap that runs inside this node
        parameters=[planner_config, costmaps_config],
    )

    # Controller server: follows the path at 20 Hz using the local costmap (which runs inside this node)
    controller = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        # local_planner.yaml for the controller, costmaps.yaml for the local costmap that runs inside this node
        parameters=[controller_config, costmaps_config],
        remappings=[
            ('cmd_vel', 'cmd_vel_nav'),        # output: raw command, to the velocity smoother (not straight to the wheels)
            ('odom', '/odometry/filtered'),    # input: robot speed from the EKF
        ],
    )

    # Behavior server: recoveries the BT calls when stuck (spin, back up, wait)
    behaviors = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[nav2_config],
        remappings=[
            ('cmd_vel', 'cmd_vel_nav'),        # output: through the smoother and collision monitor too, like the controller
        ],
    )

    # BT navigator: receives goals (/navigate_to_pose) and runs our behavior tree, which calls the servers above
    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        # The tree paths depend on where the packages are installed, so they're set here instead of in the YAML
        parameters=[bt_config, {
            'default_nav_to_pose_bt_xml': bt_xml,
            'default_nav_through_poses_bt_xml': bt_through_poses_xml,
        }],
    )

    # Velocity smoother: limits speed and acceleration so the tall robot doesn't jerk or tip
    velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        output='screen',
        parameters=[nav2_config],
        remappings=[
            ('cmd_vel', 'cmd_vel_nav'),        # input: from the controller and behaviors
            # output stays on cmd_vel_smoothed, which the collision monitor reads
        ],
    )

    # Collision monitor: final safety check on the lidar before /cmd_vel. Topics are set in nav2.yaml
    # (cmd_vel_smoothed in, cmd_vel out) so no remapping is needed
    collision_monitor = Node(
        package='nav2_collision_monitor',
        executable='collision_monitor',
        name='collision_monitor',
        output='screen',
        parameters=[nav2_config],
    )

    # Lifecycle manager: configures then activates every node in lifecycle_nodes, and stops them all if one dies
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'autostart': autostart,            # true = bring everything up immediately at launch
            'node_names': lifecycle_nodes,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='true in the sim (follow Gazebo /clock), false on the real robot'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Automatically configure and activate all Nav2 nodes'),
        SetParameter(name='use_sim_time', value=use_sim_time),  # Must come before the nodes, it only applies to nodes after it
        planner, controller, behaviors, bt_navigator, velocity_smoother, collision_monitor,
        lifecycle_manager,
    ])
