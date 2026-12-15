import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_sim = get_package_share_directory('limo_gazebo_sim')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    urdf_file = os.path.join(pkg_sim, 'urdf', 'limo_pro.urdf')
    world_file = os.path.join(pkg_sim, 'worlds', 'test_arena.world')
    map_file = os.path.join(pkg_sim, 'maps', 'test_arena.yaml')
    nav2_params_file = os.path.join(pkg_sim, 'config', 'nav2_params.yaml')
    rviz_config_file = os.path.join(pkg_nav2_bringup, 'rviz', 'nav2_default_view.rviz')

    with open(urdf_file, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    gui_arg = DeclareLaunchArgument(
        'gui', default_value='true', description='Start Gazebo client GUI'
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true', description='Start RViz2 visualization'
    )

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world_file}.items(),
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('gui')),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': robot_description,
        }],
    )

    spawn_limo = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'limo_pro',
            '-file', urdf_file,
            '-x', '-1.8',
            '-y', '-1.2',
            '-z', '0.06',
        ],
        output='screen',
    )

    # Nav2 Localization (map_server + amcl)
    localization_launch = TimerAction(
        period=4.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_nav2_bringup, 'launch', 'localization_launch.py')
                ),
                launch_arguments={
                    'map': map_file,
                    'use_sim_time': 'True',
                    'params_file': nav2_params_file,
                    'autostart': 'True',
                }.items(),
            )
        ],
    )

    # Nav2 Planner + Controller + Lifecycle Manager + BT-free /navigate_to_pose bridge
    nav2_core_nodes = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='nav2_controller',
                executable='controller_server',
                output='screen',
                parameters=[nav2_params_file],
            ),
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                output='screen',
                parameters=[nav2_params_file],
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'autostart': True,
                    'node_names': ['controller_server', 'planner_server'],
                }],
            ),
            Node(
                package='limo_gazebo_sim',
                executable='bt_free_navigator.py',
                name='bt_free_navigator',
                output='screen',
                parameters=[{'use_sim_time': True}],
            ),
        ],
    )

    rviz_node = TimerAction(
        period=6.0,
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', rviz_config_file],
                parameters=[{'use_sim_time': True}],
                output='screen',
                condition=IfCondition(LaunchConfiguration('rviz')),
            )
        ],
    )

    init_pose = TimerAction(
        period=10.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'topic', 'pub', '--once', '/initialpose',
                    'geometry_msgs/msg/PoseWithCovarianceStamped',
                    '{header: {frame_id: map}, pose: {pose: {position: {x: -1.8, y: -1.2, z: 0.0}, orientation: {w: 1.0}}}}',
                ],
                output='screen',
            )
        ],
    )

    return LaunchDescription([
        gui_arg,
        rviz_arg,
        gzserver,
        gzclient,
        robot_state_publisher,
        spawn_limo,
        localization_launch,
        nav2_core_nodes,
        rviz_node,
        init_pose,
    ])
