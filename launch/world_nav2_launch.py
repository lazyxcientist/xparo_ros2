"""Nav2 in XPARO World with one command:

    ros2 launch xparo world_nav2_launch.py urdf:=<your robot's .urdf or .xacro> xparo_project_id:=<id> xparo_stage:=development

It starts, all on World's simulated time:
  rosbridge              the World page connects to it (ws://localhost:9090)
  xparo                  in sim mode: it sends the robot model to the project and opens the World page
  robot_state_publisher  only with urdf:=
  SLAM                   slam_toolbox; or, with slam:=false map:=<map.yaml>, AMCL in your own map
  Nav2                   with config/world_nav2/nav2_<ROS_DISTRO>.yaml: a goal can lie outside SLAM's map
  RViz                   the view follows the robot
Your robot has its own launch files? Leave urdf:= out and switch off here what they start: rosbridge:= xparo:= slam:= nav2:=
rviz:= (true or false). slam:=false without a map is allowed too: then World sends map -> odom, the robot's true position.

The nodes are started here one by one, not through Nav2's own bringup package: on Jazzy that package brings Gazebo along.
"""
import os

import launch.logging
import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node, SetParameter
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue

ROS_DISTRO = os.environ.get('ROS_DISTRO', '').lower()

# Nav2's nodes, as its own navigation launch file starts them: (package, plugin, node name, remappings). One list per
# release, because they differ: Jazzy has the route server, the collision monitor and the docking server. What drives the
# robot (/cmd_vel) is always the last of the chain: the velocity smoother on Humble, the collision monitor on Jazzy (its
# topics are in the settings file). The lifecycle manager starts the nodes in this order.
_NAV = ('cmd_vel', 'cmd_vel_nav')
NAV2 = {
    'humble': [                                                                                           # Nav2 1.1
        ('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server', [_NAV]),
        ('nav2_smoother', 'nav2_smoother::SmootherServer', 'smoother_server', []),
        ('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server', []),
        ('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server', []),
        ('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator', []),
        ('nav2_waypoint_follower', 'nav2_waypoint_follower::WaypointFollower', 'waypoint_follower', []),
        ('nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother', 'velocity_smoother',
         [_NAV, ('cmd_vel_smoothed', 'cmd_vel')]),
    ],
    'jazzy': [                                                                                            # Nav2 1.3
        ('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server', [_NAV]),
        ('nav2_smoother', 'nav2_smoother::SmootherServer', 'smoother_server', []),
        ('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server', []),
        ('nav2_route', 'nav2_route::RouteServer', 'route_server', []),
        ('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server', [_NAV]),
        ('nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother', 'velocity_smoother', [_NAV]),
        ('nav2_collision_monitor', 'nav2_collision_monitor::CollisionMonitor', 'collision_monitor', []),
        ('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator', []),
        ('nav2_waypoint_follower', 'nav2_waypoint_follower::WaypointFollower', 'waypoint_follower', []),
        ('opennav_docking', 'opennav_docking::DockingServer', 'docking_server', []),
    ],
}
LOCALIZATION = [('nav2_map_server', 'nav2_map_server::MapServer', 'map_server', []),
                ('nav2_amcl', 'nav2_amcl::AmclNode', 'amcl', [])]
TOO_OLD = ('foxy', 'galactic')              # their Nav2 has no velocity smoother
# Tested on Humble and Jazzy. The others get the list and the settings of the nearer one, and one line that says so.
RELEASE = ROS_DISTRO if ROS_DISTRO in NAV2 else 'humble' if ROS_DISTRO in TOO_OLD + ('iron',) else 'jazzy'
# argument -> (the packages it needs, the apt package that has them)
PARTS = {'rosbridge': (['rosbridge_server'], 'rosbridge-suite'),
         'slam': (['slam_toolbox'], 'slam-toolbox'),
         'nav2': (sorted({n[0] for n in NAV2[RELEASE] + LOCALIZATION} | {'nav2_lifecycle_manager'}), 'navigation2'),
         'rviz': (['rviz2', 'nav2_rviz_plugins'], 'rviz2')}


def _yes(context, name):
    value = LaunchConfiguration(name).perform(context).strip().lower()
    if value not in ('true', 'false', '1', '0'):
        raise RuntimeError('%s:=%s: say true or false' % (name, value))
    return value in ('true', '1')


def _installed(package):
    try:
        get_package_share_directory(package)
    except PackageNotFoundError:
        return False
    return True


def _need(parts):
    """One message with the whole apt line, instead of one missing package after the other."""
    missing = [part for part in parts if not all(_installed(package) for package in PARTS[part][0])]
    if missing:
        raise RuntimeError('Not installed on this computer: %s. Run: sudo apt install %s  (or switch it off: %s)' % (
            ', '.join(PARTS[p][1] for p in missing), ' '.join('ros-%s-%s' % (ROS_DISTRO, PARTS[p][1]) for p in missing),
            ' '.join(p + ':=false' for p in missing)))


def _robot_description(urdf):
    if urdf.startswith('package://'):
        package, _, rest = urdf[len('package://'):].partition('/')
        urdf = os.path.join(get_package_share_directory(package), rest)
    urdf = os.path.expanduser(urdf)
    if urdf.endswith('.xacro'):
        try:
            import xacro
        except ImportError:
            raise RuntimeError('%s needs xacro. Run: sudo apt install ros-%s-xacro' % (urdf, ROS_DISTRO)) from None
        return xacro.process_file(urdf).toxml()
    with open(urdf, encoding='utf-8') as f:
        return f.read()


def _slam_settings():
    """slam_toolbox's own settings for this release, with two changes:
    base_frame: base_link (the stock file says base_footprint, which not every robot has);
    use_response_expansion off: when nothing in a scan matches, as often in the open, the stock setting turns the robot by
    up to 60 degrees more until something does, and that can be another lamp (measured with a lidar of 3.5 m: on 4 of 15
    streets the heading jumped by 55 to 69 degrees). Off, SLAM goes on with the odometry until something matches."""
    stock = os.path.join(get_package_share_directory('slam_toolbox'), 'config', 'mapper_params_online_sync.yaml')
    with open(stock, encoding='utf-8') as f:
        settings = yaml.safe_load(f)
    settings['slam_toolbox']['ros__parameters'].update(base_frame='base_link', use_response_expansion=False)
    path = os.path.join(launch.logging.launch_config.log_dir, 'slam_params.yaml')      # beside this launch's logs, not one more file in /tmp
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(settings, f)
    return path


def _manager(names):
    """What a Nav2 lifecycle manager is told: start these nodes, in this order.
    bond_timeout 0: when World's page pauses (a hidden tab), /clock stands, and a node that waits for a transform of that
    moment (Jazzy's collision monitor) stops answering. The manager would take it for dead after 4 s and shut Nav2 down; so
    Nav2 waits, and goes on with the page."""
    return {'use_sim_time': True, 'autostart': True, 'bond_timeout': 0.0, 'node_names': names}


def _composed(nodes, settings, manager, extra=None):
    """The nodes and their lifecycle manager, loaded into nav2_container (one process, as Nav2 does it itself)."""
    load = [ComposableNode(package=package, plugin=plugin, name=name, remappings=remappings,
                           parameters=[settings, {'use_sim_time': True}, (extra or {}).get(name, {})])
            for package, plugin, name, remappings in nodes]
    load.append(ComposableNode(package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
                               name=manager, parameters=[_manager([n[2] for n in nodes])]))
    return LoadComposableNodes(target_container='nav2_container', composable_node_descriptions=load)


def _start(context):
    get = lambda name: LaunchConfiguration(name).perform(context).strip()   # noqa: E731
    here = os.path.join(get_package_share_directory('xparo'), 'config', 'world_nav2')
    on = [part for part in PARTS if _yes(context, part)]
    urdf, map_yaml = get('urdf'), os.path.expanduser(get('map'))
    settings = os.path.expanduser(get('params_file')) or os.path.join(here, 'nav2_%s.yaml' % RELEASE)
    actions = []
    if 'rviz' in on and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        on.remove('rviz')
        actions.append(LogInfo(msg='No desktop here (DISPLAY is not set): RViz is not started.'))
    if 'nav2' in on and ROS_DISTRO in TOO_OLD:
        raise RuntimeError("The Nav2 of ROS 2 %s is too old for this launch file (Humble or newer): add nav2:=false and "
                           'start your own Nav2' % ROS_DISTRO)
    if 'nav2' in on and ROS_DISTRO not in NAV2:
        actions.append(LogInfo(msg="Nav2 with XPARO World is tested on Humble and Jazzy, not on '%s': this uses the nodes "
                                   'and settings of %s.' % (ROS_DISTRO, RELEASE)))
    if 'slam' in on and map_yaml:
        raise RuntimeError('map:= needs slam:=false: with slam:=true slam_toolbox makes the map')
    _need(on)
    if 'rosbridge' in on:
        actions.append(GroupAction([IncludeLaunchDescription(
            AnyLaunchDescriptionSource(os.path.join(get_package_share_directory('rosbridge_server'), 'launch',
                                                    'rosbridge_websocket_launch.xml')),
            launch_arguments={
                'address': get('rosbridge_address'), 'port': get('rosbridge_port'),
                # Humble's rosbridge has both on false: then a World goal or call holds everything World sends
                # (/clock, /tf, /scan) until Nav2 has ended it
                'send_action_goals_in_new_thread': 'true', 'call_services_in_new_thread': 'true'}.items())]))
    if urdf:
        text = _robot_description(urdf)
        if '"base_link"' not in text and "'base_link'" not in text:
            actions.append(LogInfo(msg='This URDF has no link base_link, and the settings for SLAM and Nav2 use that frame: '
                                       'add it, or give your own params_file:= and slam_params_file:=.'))
        actions.append(Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
                            parameters=[{'use_sim_time': True, 'robot_description': ParameterValue(text, value_type=str)}]))
    if 'slam' in on:
        # From Jazzy on slam_toolbox must be activated. Its own launch file does that when it hears that the node is
        # configured, and that message can get lost while the node is new: then there is no map frame, and Nav2 waits for it
        # for ever (4 of 52 starts). Nav2's manager asks the node and waits for its answer.
        managed = RELEASE != 'humble' and _installed('nav2_lifecycle_manager')
        actions.append(GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('slam_toolbox'), 'launch',
                                                       'online_sync_launch.py')),
            launch_arguments={'use_sim_time': 'true', 'autostart': 'false' if managed else 'true',
                              'slam_params_file': os.path.expanduser(get('slam_params_file')) or _slam_settings()}.items())]))
        if managed:
            actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', output='screen',
                                name='lifecycle_manager_slam', parameters=[_manager(['slam_toolbox'])],
                                # only warnings: "Managed nodes are active" in the terminal shall mean that Nav2 is ready
                                arguments=['--ros-args', '--log-level', 'lifecycle_manager_slam:=warn']))
    if 'nav2' in on:
        files = [settings]
        if map_yaml and not get('params_file'):
            files.append(os.path.join(here, 'with_map.yaml'))
        nav2 = [SetParameter('use_sim_time', True),       # for the whole process: the costmaps are nodes of their own in it
                Node(package='rclcpp_components', executable='component_container_isolated', name='nav2_container',
                     parameters=files, output='screen')]
        if map_yaml:
            nav2.append(_composed(LOCALIZATION, settings, 'lifecycle_manager_localization',
                                  {'map_server': {'yaml_filename': map_yaml}}))
        nav2.append(_composed(NAV2[RELEASE], settings, 'lifecycle_manager_navigation'))
        actions.append(GroupAction(nav2))
    if 'rviz' in on:
        actions.append(Node(package='rviz2', executable='rviz2', output='screen', parameters=[{'use_sim_time': True}],
                            arguments=['-d', os.path.expanduser(get('rviz_config')) or os.path.join(here, 'world_nav2.rviz')]))
    return actions


def generate_launch_description():
    arg = DeclareLaunchArgument
    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        arg('urdf', default_value='', description="your robot's .urdf or .xacro file (a path or package://<package>/<path>): starts "
            'robot_state_publisher with it. Leave it out when your own launch files do that'),
        arg('rosbridge', default_value='true', description='start rosbridge, which the World page connects to'),
        arg('rosbridge_address', default_value='127.0.0.1', description='where rosbridge listens: this computer only. In a Docker '
            'container: 0.0.0.0, with the port published as -p 127.0.0.1:9090:9090'),
        arg('rosbridge_port', default_value='9090', description="rosbridge's port; the World page's default is 9090"),
        arg('xparo', default_value='true', description='start xparo in sim mode (needs xparo_project_id:=): it sends the robot model '
            'and opens the World page'),
        arg('slam', default_value='true', description='start slam_toolbox. false: AMCL with map:=, or World\'s true position'),
        arg('map', default_value='', description='with slam:=false: the .yaml of your map; starts the map server and AMCL'),
        arg('nav2', default_value='true', description='start Nav2'),
        arg('params_file', default_value='', description="your own Nav2 settings; '' = config/world_nav2/nav2_<ROS_DISTRO>.yaml of "
            'this package (copy it and change the copy)'),
        arg('slam_params_file', default_value='', description="your own slam_toolbox settings; '' = its stock settings with base_link"),
        arg('rviz', default_value='true', description='start RViz'),
        arg('rviz_config', default_value='', description="your own RViz layout; '' = config/world_nav2/world_nav2.rviz of this package"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('xparo'), 'launch', 'xparo_launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items(), condition=IfCondition(LaunchConfiguration('xparo'))),
        OpaqueFunction(function=_start),
    ])
