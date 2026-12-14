"""
Nav2 for the Shoprover: only the servers that are used, instead of
nav2_bringup/bringup_launch.py (which also starts smoother_server,
route_server, waypoint_follower and docking_server).

    ros2 launch controller_package nav2.launch.py params_file:=<nav2.yaml> map:=<map.yaml>
    ros2 launch controller_package nav2.launch.py params_file:=... map:=... use_composition:=False
        # one process per node (CPU per node in top)

params_file and map are required (no default).

Started:
  localization  map_server, amcl                      (lifecycle_manager_localization)
  navigation    controller_server, planner_server,    (lifecycle_manager_navigation)
                behavior_server, bt_navigator,
                velocity_smoother, collision_monitor
cmd_vel chain (as in nav2_bringup):
  controller_server / behavior_server -> cmd_vel_nav -> velocity_smoother
  -> cmd_vel_smoothed -> collision_monitor -> cmd_vel
The Following Server is started by uwb_package/launch/uwb.launch.py.

Parameters: one file for all nodes (params_file); each node reads its own
block. The lifecycle managers also read theirs (lifecycle_manager_navigation,
lifecycle_manager_localization), e.g. for bond_timeout.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import RewrittenYaml

# (package, executable, plugin, node name, extra remappings)
LOCALIZATION = [
    ('nav2_map_server', 'map_server', 'nav2_map_server::MapServer', 'map_server', []),
    ('nav2_amcl', 'amcl', 'nav2_amcl::AmclNode', 'amcl', []),
]
NAVIGATION = [
    ('nav2_controller', 'controller_server', 'nav2_controller::ControllerServer',
     'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_planner', 'planner_server', 'nav2_planner::PlannerServer', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', 'behavior_server::BehaviorServer',
     'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_velocity_smoother', 'velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother',
     'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_collision_monitor', 'collision_monitor', 'nav2_collision_monitor::CollisionMonitor',
     'collision_monitor', []),
    ('nav2_bt_navigator', 'bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator', []),
]
CONTAINER = 'nav2_container'


def generate_launch_description():
    params_file = LaunchConfiguration('params_file')
    map_yaml = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')

    configured_params = ParameterFile(
        RewrittenYaml(source_file=params_file, root_key='',
                      param_rewrites={'use_sim_time': use_sim_time, 'autostart': autostart},
                      convert_types=True),
        allow_substs=True)
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    # map:= always wins over yaml_filename in the params file
    extra_params = {'map_server': {'yaml_filename': map_yaml}}

    def manager_params(names):
        return [configured_params, {'autostart': autostart, 'node_names': names}]

    groups = [('lifecycle_manager_localization', LOCALIZATION),
              ('lifecycle_manager_navigation', NAVIGATION)]

    # --- one process per node ---
    nodes = []
    for manager, entries in groups:
        for package, executable, _, name, extra_remaps in entries:
            nodes.append(Node(
                package=package, executable=executable, name=name, output='screen',
                respawn=use_respawn, respawn_delay=2.0,
                parameters=[configured_params] + ([extra_params[name]] if name in extra_params else []),
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings + extra_remaps))
        nodes.append(Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager', name=manager,
            output='screen', arguments=['--ros-args', '--log-level', log_level],
            parameters=manager_params([e[3] for e in entries])))
    separate = GroupAction(condition=UnlessCondition(use_composition), actions=nodes)

    # --- all nodes in one container (less CPU: one process, one DDS participant) ---
    composable = []
    for manager, entries in groups:
        for package, _, plugin, name, extra_remaps in entries:
            composable.append(ComposableNode(
                package=package, plugin=plugin, name=name,
                parameters=[configured_params] + ([extra_params[name]] if name in extra_params else []),
                remappings=remappings + extra_remaps))
        composable.append(ComposableNode(
            package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
            name=manager, parameters=manager_params([e[3] for e in entries])))
    composed = GroupAction(condition=IfCondition(use_composition), actions=[
        Node(name=CONTAINER, package='rclcpp_components',
             executable='component_container_isolated', output='screen',
             parameters=[configured_params, {'autostart': autostart}],
             arguments=['--ros-args', '--log-level', log_level],
             remappings=remappings),
        LoadComposableNodes(target_container=CONTAINER, composable_node_descriptions=composable),
    ])

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument('params_file', description='Nav2 parameter file (all nodes), required'),
        DeclareLaunchArgument('map', description='map yaml for the map_server, required'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('use_composition', default_value='True',
                              description='True: one container; False: one process per node'),
        DeclareLaunchArgument('use_respawn', default_value='False',
                              description='restart crashed nodes (only use_composition:=False)'),
        DeclareLaunchArgument('log_level', default_value='info'),
        separate,
        composed,
    ])
