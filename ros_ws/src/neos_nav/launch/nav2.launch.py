import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

# Starts Nav2 and every server runs as its own node plus the lifecycle manager that brings them up

def generate_launch_description():
    pkg = get_package_share_directory('neos_nav')
    behavior_config = os.path.join(pkg, 'config', 'behavior_server.yaml')
    vel_smoother_config = os.path.join(pkg, 'config', 'velocity_smoother.yaml')
    collision_monitor_config = os.path.join(pkg, 'config', 'collision_monitor.yaml')
    costmaps_config = os.path.join(pkg, 'config', 'costmaps.yaml')
    bt_config = os.path.join(pkg, 'config', 'bt_navigator.yaml')
    global_planner_config = os.path.join(pkg, 'config', 'global_planner.yaml')
    local_planner_config = os.path.join(pkg, 'config', 'local_planner.yaml')
    bt_to_pose_xml = os.path.join(pkg, 'behavior_trees', 'navigate_to_pose.xml')              # Our tree for single goals
    bt_through_poses_xml = os.path.join(pkg, 'behavior_trees', 'navigate_through_poses.xml')  # Our tree for waypoints (list of poses)

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart') # true = bringup all nav2 servers immediately at launch
    lifecycle_nodes = [ # Every name here must match a node's name= below. A missing name = that node never activates and Nav2 silently does nothing.
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator', # bt_navigator order in this list matters. Comes after the servers it calls
        'velocity_smoother',
        'collision_monitor',
    ]

    global_planner = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[global_planner_config, costmaps_config],
    )

    local_planner = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[local_planner_config, costmaps_config],
        remappings=[
            ('cmd_vel', 'cmd_vel_nav'),     # output: remap so it goes to the velocity smoother and not straight to the wheels
            ('odom', '/odometry/filtered'), # input: remap so robot speed comes from the EKF
        ])

    behaviors = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[behavior_config],
        remappings=[
            ('cmd_vel', 'cmd_vel_nav'), # output: remap so it goes through the smoother
        ])

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[bt_config, {'default_nav_to_pose_bt_xml': bt_to_pose_xml, 'default_nav_through_poses_bt_xml': bt_through_poses_xml}],
    )

    velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        output='screen',
        parameters=[vel_smoother_config],
        remappings=[
            ('cmd_vel', 'cmd_vel_nav'), # input: remapped so it takes cmd_vel_nav from the controller and behaviors
        ])

    collision_monitor = Node(
        package='nav2_collision_monitor',
        executable='collision_monitor',
        name='collision_monitor',
        output='screen',
        parameters=[collision_monitor_config],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'autostart': autostart,
            'node_names': lifecycle_nodes,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false', description='Are you running in simulation?'),
        DeclareLaunchArgument('autostart', default_value='true', description='Automatically configure and activate all Nav2 nodes'),
        SetParameter(name='use_sim_time', value=use_sim_time),  # Must come before the nodes, it only applies to nodes after it
        global_planner, local_planner, behaviors, bt_navigator, velocity_smoother, collision_monitor, lifecycle_manager,
    ])