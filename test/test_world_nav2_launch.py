"""2026-12-26 (NV2): Nav2 in XPARO World with one command, launch/world_nav2_launch.py.

On a clean Humble system none of the README's three Nav2 commands started: two need files or packages that Humble's Nav2
does not have, the third wants a map. On Jazzy they need Nav2's bringup package, which installs Gazebo. So the launch file
starts Nav2's nodes itself, with its own settings files.

These rows build its launch description for both releases in a ROS index that holds only what the README's install line
brings: nav2_bringup and gazebo_ros are missing there, as on a user's system (on a developer's laptop they are often
installed, and a hidden dependency would not show). Nothing is started, and Nav2 need not be installed; the rows that
compare with the installed Nav2 skip without it.
"""
import importlib.util
import io
import os
import re
import sys
import tokenize
import xml.etree.ElementTree as ET

import pytest
import yaml

pytest.importorskip('launch_ros')
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory   # noqa: E402

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LAUNCH = os.path.join(PKG, 'launch', 'world_nav2_launch.py')
CONFIG = os.path.join(PKG, 'config', 'world_nav2')
RELEASES = ['humble', 'jazzy']
SLAMS_MANAGER = {'humble': set(), 'jazzy': {'lifecycle_manager'}}           # Humble's slam_toolbox needs none
REAL_PREFIXES = os.environ.get('AMENT_PREFIX_PATH', '')

# what `ros-<release>-rosbridge-suite ros-<release>-navigation2 ros-<release>-slam-toolbox ros-<release>-rviz2` bring
# of what the launch file asks for by name
INSTALLED = {'rosbridge_server', 'slam_toolbox', 'rviz2', 'nav2_rviz_plugins', 'nav2_amcl', 'nav2_behaviors',
             'nav2_bt_navigator', 'nav2_controller', 'nav2_lifecycle_manager', 'nav2_map_server', 'nav2_planner',
             'nav2_smoother', 'nav2_velocity_smoother', 'nav2_waypoint_follower', 'nav2_collision_monitor', 'nav2_route'}
ONLY_JAZZY = {'opennav_docking'}

# the part of rosbridge_websocket_launch.xml that matters here, with Humble's defaults (rosbridge 2.0.8)
ROSBRIDGE = '''<launch>
  <arg name="port" default="9090"/>
  <arg name="address" default=""/>
  <arg name="call_services_in_new_thread" default="false"/>
  <arg name="send_action_goals_in_new_thread" default="false"/>
  <node name="rosbridge_websocket" pkg="rosbridge_server" exec="rosbridge_websocket" output="screen">
    <param name="port" value="$(var port)"/>
    <param name="address" value="$(var address)"/>
    <param name="call_services_in_new_thread" value="$(var call_services_in_new_thread)"/>
    <param name="send_action_goals_in_new_thread" value="$(var send_action_goals_in_new_thread)"/>
  </node>
</launch>'''
SLAM = '''from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'), DeclareLaunchArgument('slam_params_file', default_value=''),
        Node(package='slam_toolbox', executable='sync_slam_toolbox_node', name='slam_toolbox',
             parameters=[LaunchConfiguration('slam_params_file'), {'use_sim_time': LaunchConfiguration('use_sim_time')}])])
'''
# Jazzy's activates the node itself, on a launch event, if autostart is true
SLAM_JAZZY = SLAM.replace("'use_sim_time', default_value='false'), ",
                          "'use_sim_time', default_value='false'), DeclareLaunchArgument('autostart', default_value='true'),\n        "
                          ).replace("('use_sim_time')}])", "('use_sim_time'),\n             'activates itself': LaunchConfiguration('autostart')}])")
URDF = '<robot name="r"><link name="base_link"/><link name="scan"/></robot>'


def _write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)
    return path


@pytest.fixture
def ros(tmp_path, monkeypatch):
    """A ROS system with the given packages: ros('humble') or ros('jazzy', without={'slam_toolbox'})."""
    prefix = str(tmp_path / 'opt_ros')

    def make(release, without=(), real=False):
        names = {'xparo', 'launch'} | INSTALLED | (ONLY_JAZZY if release == 'jazzy' else set())
        monkeypatch.setenv('AMENT_PREFIX_PATH', REAL_PREFIXES)
        shares = {'xparo': PKG, 'launch': get_package_share_directory('launch')}   # launch reads its own grammar file there
        for name in names - set(shares) if real else ():
            try:
                shares[name] = get_package_share_directory(name)
            except PackageNotFoundError:
                pytest.skip('%s is not installed here' % name)
        for name in names - set(without):
            _write(os.path.join(prefix, 'share/ament_index/resource_index/packages', name), '')
            if name in shares:
                os.symlink(shares[name], os.path.join(prefix, 'share', name))
            else:
                _write(os.path.join(prefix, 'share', name, 'package.xml'), '')
        if not real:
            _write(prefix + '/share/rosbridge_server/launch/rosbridge_websocket_launch.xml', ROSBRIDGE)
            _write(prefix + '/share/slam_toolbox/launch/online_sync_launch.py', SLAM if release == 'humble' else SLAM_JAZZY)
            _write(prefix + '/share/slam_toolbox/config/mapper_params_online_sync.yaml',
                   'slam_toolbox:\n  ros__parameters:\n    base_frame: base_footprint\n    odom_frame: odom\n')
        monkeypatch.setenv('AMENT_PREFIX_PATH', prefix)      # nothing else: neither nav2_bringup nor gazebo_ros
        monkeypatch.setenv('ROS_DISTRO', release)
        monkeypatch.setenv('DISPLAY', ':0')
        monkeypatch.setenv('RCUTILS_LOGGING_BUFFERED_STREAM', '1')    # the launch sets it; so it is put back afterwards
        for name in ('nav2_bringup', 'gazebo_ros'):
            with pytest.raises(PackageNotFoundError):
                get_package_share_directory(name)
    return make


def _module():
    spec = importlib.util.spec_from_file_location('world_nav2_launch_test', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Started:
    """What the launch file would start for `name:=value` arguments, read from its description without starting it."""

    def __init__(self, **arguments):
        from launch import LaunchContext
        self.nodes, self.components, self.says, self.events = {}, [], [], []
        self.context = LaunchContext()
        self.context.launch_configurations.update(arguments)
        self._walk(_module().generate_launch_description().entities)

    def _walk(self, entities):
        from launch.actions import EmitEvent, ExecuteProcess, LogInfo
        from launch.utilities import perform_substitutions
        from launch_ros.actions import LoadComposableNodes, Node
        for entity in entities or []:
            if not isinstance(entity, (Node, LoadComposableNodes, ExecuteProcess)):
                if isinstance(entity, LogInfo):
                    self.says.append(perform_substitutions(self.context, entity.msg))
                if isinstance(entity, EmitEvent) and (entity.condition is None or entity.condition.evaluate(self.context)):
                    self.events.append(type(entity.event).__name__)
                self._walk(entity.visit(self.context))       # an include, a group, an argument: its condition counts
            elif entity.condition is None or entity.condition.evaluate(self.context):
                self._keep(entity)

    def _keep(self, entity):
        from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
        from launch_ros.actions import LoadComposableNodes, Node
        from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
        from launch_ros.utilities import evaluate_parameters

        def text(value):
            return perform_substitutions(self.context, normalize_to_list_of_substitutions(value))
        if isinstance(entity, LoadComposableNodes):
            for description in entity._LoadComposableNodes__composable_node_descriptions:
                request = get_composable_node_load_request(description, self.context)
                self.components.append({
                    'package': request.package_name, 'plugin': request.plugin_name, 'name': request.node_name,
                    'container': entity._LoadComposableNodes__target_container, 'remaps': list(request.remap_rules),
                    'params': {p.name: p.value for p in request.parameters}})
        elif isinstance(entity, Node):
            params, files = {}, []
            for item in evaluate_parameters(self.context, entity._Node__parameters):
                if isinstance(item, dict):
                    params.update(item)
                else:
                    files.append(str(item))
            executable = text(entity._Node__node_executable)
            self.nodes[executable] = {
                'package': text(entity._Node__package), 'params': params, 'files': files,
                'arguments': [text(a) for a in entity._Node__arguments or []],
                'sim_time_for_all': ('use_sim_time', True) in [
                    p for p in self.context.launch_configurations.get('global_params', []) if isinstance(p, tuple)]}

    def names(self):
        return [c['name'] for c in self.components]


# ------------------------------------------------------------------ what starts

@pytest.mark.parametrize('release', RELEASES)
def test_one_command_starts_everything_without_nav2_bringup_and_gazebo(ros, release, tmp_path):
    ros(release)
    s = Started(urdf=_write(str(tmp_path / 'robot.urdf'), URDF))
    assert set(s.nodes) == {'rosbridge_websocket', 'robot_state_publisher', 'sync_slam_toolbox_node', 'rviz2', 'xparo_ros',
                            'component_container_isolated'} | SLAMS_MANAGER[release]
    assert s.nodes['robot_state_publisher']['params'] == {'use_sim_time': True, 'robot_description': URDF}
    assert s.nodes['xparo_ros']['params']['xparo_sim'] == 'true'            # sim mode: it opens the World page
    assert s.nodes['rviz2']['arguments'] == ['-d', os.path.join(CONFIG, 'world_nav2.rviz').replace(PKG, _share())]
    slam = s.nodes['sync_slam_toolbox_node']
    assert slam['params']['use_sim_time'] is True
    with open(slam['files'][0], encoding='utf-8') as f:
        assert yaml.safe_load(f)['slam_toolbox']['ros__parameters'] == {
            'base_frame': 'base_link', 'odom_frame': 'odom', 'use_response_expansion': False}


def _share():
    return get_package_share_directory('xparo')


def test_slam_starts_every_time(ros):
    """Measured on Jazzy: 4 of 52 starts had no SLAM (it said "inactive"), and Nav2 waited for its map frame for ever.
    slam_toolbox's own launch file activates the node when it hears that it is configured, and a new node's first message can
    get lost. Nav2's lifecycle manager asks the node and waits for its answer."""
    ros('jazzy')
    s = Started()
    assert s.nodes['sync_slam_toolbox_node']['params']['activates itself'] in (False, 'false')      # not both of them
    assert s.nodes['lifecycle_manager']['package'] == 'nav2_lifecycle_manager'
    assert s.nodes['lifecycle_manager']['params'] == {
        'use_sim_time': True, 'autostart': True, 'bond_timeout': 0.0, 'node_names': ('slam_toolbox',)}
    # it is ready seconds before Nav2 is, and the README waits for the line "Managed nodes are active"
    assert s.nodes['lifecycle_manager']['arguments'][-1] == 'lifecycle_manager_slam:=warn'
    assert 'lifecycle_manager' not in Started(slam='false').nodes


def test_slam_without_nav2_on_the_computer_activates_itself(ros):
    ros('jazzy', without={n for n in INSTALLED if n.startswith('nav2_')} | ONLY_JAZZY)
    s = Started(nav2='false', rviz='false')
    assert s.nodes['sync_slam_toolbox_node']['params']['activates itself'] in (True, 'true')
    assert 'lifecycle_manager' not in s.nodes


@pytest.mark.parametrize('release, count', [('humble', 7), ('jazzy', 10)])
def test_nav2s_nodes_and_their_manager(ros, release, count):
    """All in one process, all on sim time with this release's settings; the manager starts exactly these."""
    ros(release)
    s = Started()
    *nodes, manager = s.components
    assert len(nodes) == count and {c['container'] for c in s.components} == {'nav2_container'}
    assert manager['name'] == 'lifecycle_manager_navigation' and manager['package'] == 'nav2_lifecycle_manager'
    assert list(manager['params']['node_names'].string_array_value) == [c['name'] for c in nodes]
    assert manager['params']['autostart'].bool_value is True
    assert manager['params']['bond_timeout'].double_value == 0.0            # measured: with 4.0 a page that pauses for 5 s ends Jazzy's Nav2
    assert all(c['params']['use_sim_time'].bool_value is True for c in s.components)
    assert s.nodes['component_container_isolated']['files'] == [
        os.path.join(_share(), 'config', 'world_nav2', 'nav2_%s.yaml' % release)]
    assert s.nodes['component_container_isolated']['sim_time_for_all']      # the costmaps are nodes of their own in it
    by_name = {c['name']: c for c in nodes}
    assert list(by_name['planner_server']['params']['planner_plugins'].string_array_value) == ['GridBased']
    # one node drives the robot, the last of the chain: Humble's velocity smoother, Jazzy's collision monitor
    if release == 'humble':
        assert 'cmd_vel_smoothed:=cmd_vel' in by_name['velocity_smoother']['remaps']
        others = [n for n in ('controller_server',) if 'cmd_vel:=cmd_vel_nav' not in by_name[n]['remaps']]
    else:
        assert by_name['collision_monitor']['params']['cmd_vel_out_topic'].string_value == 'cmd_vel'
        assert by_name['collision_monitor']['params']['cmd_vel_in_topic'].string_value == 'cmd_vel_smoothed'
        others = [n for n in ('controller_server', 'behavior_server', 'velocity_smoother')
                  if 'cmd_vel:=cmd_vel_nav' not in by_name[n]['remaps']]
    assert others == []


@pytest.mark.parametrize('release', RELEASES)
def test_rosbridge_does_not_hold_the_link_while_a_goal_runs(ros, release):
    """Humble's rosbridge has both settings on false: an 8 s goal then held every message from World for 8 s."""
    ros(release)
    bridge = Started().nodes['rosbridge_websocket']['params']
    assert bridge['send_action_goals_in_new_thread'] in (True, 'true')
    assert bridge['call_services_in_new_thread'] in (True, 'true')
    assert str(bridge['port']) == '9090' and bridge['address'] == '127.0.0.1'     # what the page connects to; this computer only
    other = Started(rosbridge_address='0.0.0.0', rosbridge_port='9191').nodes['rosbridge_websocket']['params']
    assert str(other['port']) == '9191' and other['address'] == '0.0.0.0'


@pytest.mark.parametrize('release', RELEASES)
@pytest.mark.parametrize('part, node', [('rosbridge', 'rosbridge_websocket'), ('slam', 'sync_slam_toolbox_node'),
                                        ('nav2', 'component_container_isolated'), ('rviz', 'rviz2'), ('xparo', 'xparo_ros')])
def test_every_part_can_be_switched_off(ros, release, part, node):
    ros(release)
    s = Started(**{part: 'false'})
    full = {'rosbridge_websocket', 'sync_slam_toolbox_node', 'component_container_isolated', 'rviz2', 'xparo_ros'}
    assert set(s.nodes) == full - {node} | (SLAMS_MANAGER[release] if part != 'slam' else set())
    assert bool(s.components) == (part != 'nav2')


def test_xparos_own_arguments_work_here_too(ros):
    """The README's table and its patrol example: what xparo_launch.py takes is given to this one command."""
    ros('jazzy')
    xparo = Started(xparo_project_id='p-1', xparo_stage='development', xparo_task='Example: patrol A, B and back',
                    make_it_offline='true').nodes['xparo_ros']['params']
    assert (xparo['xparo_project_id'], xparo['xparo_stage']) == ('p-1', 'development')
    assert xparo['xparo_task'] == 'Example: patrol A, B and back' and xparo['xparo_make_it_offline'] == 'true'


def test_only_the_part_you_want_needs_its_package(ros):
    """Your own Nav2 bringup and this launch file for the rest: no Nav2 package is asked for."""
    ros('jazzy', without=INSTALLED - {'rosbridge_server'} | ONLY_JAZZY)
    assert set(Started(nav2='false', slam='false', rviz='false').nodes) == {'rosbridge_websocket', 'xparo_ros'}


@pytest.mark.parametrize('release', RELEASES)
def test_your_own_map_starts_amcl(ros, release, tmp_path):
    ros(release)
    map_yaml = _write(str(tmp_path / 'map.yaml'), 'image: map.pgm\n')
    s = Started(slam='false', map=map_yaml)
    assert 'sync_slam_toolbox_node' not in s.nodes
    assert s.names()[:3] == ['map_server', 'amcl', 'lifecycle_manager_localization']
    assert s.components[0]['params']['yaml_filename'].string_value == map_yaml
    assert list(s.components[2]['params']['node_names'].string_array_value) == ['map_server', 'amcl']
    assert s.components[1]['params']['base_frame_id'].string_value == 'base_link'
    # the planner knows the map's walls too; your own settings file stays as you wrote it
    files = s.nodes['component_container_isolated']['files']
    assert [os.path.basename(f) for f in files] == ['nav2_%s.yaml' % release, 'with_map.yaml']
    with open(files[1], encoding='utf-8') as f:
        assert yaml.safe_load(f)['global_costmap']['global_costmap']['ros__parameters']['plugins'][0] == 'static_layer'
    mine = _write(str(tmp_path / 'mine.yaml'), 'planner_server:\n  ros__parameters: {}\n')
    assert Started(slam='false', map=map_yaml, params_file=mine).nodes['component_container_isolated']['files'] == [mine]
    with pytest.raises(RuntimeError, match='map:= needs slam:=false'):
        Started(map=map_yaml)


def test_without_slam_and_map_world_sends_the_position(ros):
    ros('jazzy')
    s = Started(slam='false')
    assert 'sync_slam_toolbox_node' not in s.nodes and 'amcl' not in s.names() and 'planner_server' in s.names()


# ------------------------------------------------------------------ what a user reads when something is missing

@pytest.mark.parametrize('release', RELEASES)
def test_missing_packages_are_one_message_with_the_apt_line(ros, release):
    ros(release, without={'rosbridge_server', 'slam_toolbox', 'nav2_planner', 'nav2_amcl'})
    with pytest.raises(RuntimeError) as error:
        Started()
    assert ('sudo apt install ros-{0}-rosbridge-suite ros-{0}-slam-toolbox ros-{0}-navigation2'.format(release)
            in str(error.value))
    assert 'rosbridge:=false slam:=false nav2:=false' in str(error.value)


def test_a_typing_error_in_a_switch_is_said(ros):
    ros('jazzy')
    with pytest.raises(RuntimeError, match='slam:=flase: say true or false'):
        Started(slam='Flase')


@pytest.mark.parametrize('release, nearer, count', [('kilted', 'jazzy', 10), ('iron', 'humble', 7)])
def test_an_untested_release_says_so(ros, release, nearer, count):
    ros('jazzy')
    os.environ['ROS_DISTRO'] = release                                      # monkeypatch puts it back
    s = Started()
    assert len(s.components) == count + 1
    assert any('tested on Humble and Jazzy' in line and release in line and nearer in line for line in s.says)


def test_a_release_with_a_nav2_that_is_too_old_says_so(ros):
    """Not "sudo apt install ros-foxy-navigation2": it would be there already."""
    ros('humble', without={'nav2_velocity_smoother'})
    os.environ['ROS_DISTRO'] = 'foxy'
    with pytest.raises(RuntimeError, match='too old for this launch file .* nav2:=false'):
        Started()
    assert 'rosbridge_websocket' in Started(nav2='false').nodes


def test_no_desktop_no_rviz(ros, monkeypatch):
    ros('jazzy', without={'rviz2'})                                         # so rviz2 need not be there either
    monkeypatch.delenv('DISPLAY')
    monkeypatch.delenv('WAYLAND_DISPLAY', raising=False)
    s = Started()
    assert 'rviz2' not in s.nodes and any('RViz is not started' in line for line in s.says)


def test_the_robots_model_as_a_path_a_package_or_a_xacro(ros, tmp_path):
    ros('jazzy')
    share = get_package_share_directory('nav2_route')                       # any package will do
    _write(os.path.join(share, 'urdf', 'my robot.urdf'), URDF)
    s = Started(urdf='package://nav2_route/urdf/my robot.urdf')
    assert s.nodes['robot_state_publisher']['params']['robot_description'] == URDF
    assert not any('base_link' in line for line in s.says)                  # (on Humble xparo's own launch file says a line)
    no_base = _write(str(tmp_path / 'no_base.urdf'), URDF.replace('base_link', 'chassis'))
    assert any('no link base_link' in line for line in Started(urdf=no_base).says)
    assert 'robot_state_publisher' not in Started().nodes                   # your own bringup publishes it
    pytest.importorskip('xacro')
    xacro = _write(str(tmp_path / 'r.urdf.xacro'), '<robot name="r" xmlns:xacro="http://www.ros.org/wiki/xacro">'
                   '<xacro:property name="n" value="base_link"/><link name="${n}"/></robot>')
    assert '<link name="base_link"' in Started(urdf=xacro).nodes['robot_state_publisher']['params']['robot_description']


def test_a_xacro_file_without_xacro_installed_says_what_to_install(ros, monkeypatch):
    """Nothing that Nav2, SLAM or RViz need brings xacro along on Humble."""
    ros('humble')
    monkeypatch.setitem(sys.modules, 'xacro', None)
    with pytest.raises(RuntimeError, match='sudo apt install ros-humble-xacro'):
        Started(urdf='/home/me/my_robot/urdf/my_robot.urdf.xacro')


def test_the_readmes_install_line_has_all_that_the_launch_file_asks_for():
    with open(os.path.join(PKG, 'README.md'), encoding='utf-8') as f:
        text = f.read()
    line = re.search(r'^sudo apt install -y (ros-\$ROS_DISTRO-rosbridge-suite (?:.*\\\n)?.*)$', text, re.M).group(1)
    there = set(line.replace('\\', '').split())
    asked = {apt for _, apt in _module().PARTS.values()} | {'xacro'}
    assert there == {'ros-$ROS_DISTRO-' + name for name in asked}


# ------------------------------------------------------------------ the settings files

def _settings(release):
    with open(os.path.join(CONFIG, 'nav2_%s.yaml' % release), encoding='utf-8') as f:
        text = f.read()
    return text, yaml.safe_load(text)


@pytest.mark.parametrize('release', RELEASES)
def test_the_settings_let_a_goal_lie_outside_slams_map(release):
    text, settings = _settings(release)
    costmap = settings['global_costmap']['global_costmap']['ros__parameters']
    assert costmap['rolling_window'] is True and costmap['width'] == costmap['height'] == 100
    assert 'static_layer' not in costmap['plugins'] and costmap['robot_base_frame'] == 'base_link'
    assert costmap['track_unknown_space'] is False      # measured before a long building: with true the robot wandered 70 m and gave up
    assert costmap['width'] / costmap['resolution'] <= 1001                 # as many cells as 50 m at 5 cm
    assert 'base_footprint' not in re.sub(r'#.*', '', text)                 # not every robot has that link
    assert text.count('WORLD:') >= 7 and 'Apache License 2.0' in text


@pytest.mark.parametrize('release', RELEASES)
def test_one_late_answer_on_a_busy_computer_does_not_end_a_goal(release):
    """Measured on Jazzy: a goal was aborted after 12 m, without an error code and without a recovery, because the planner
    said "I have your goal" later than Nav2's 20 ms. World's /clock, on which Nav2 counts them, moves 16 to 50 ms at a time."""
    assert _settings(release)[1]['bt_navigator']['ros__parameters']['default_server_timeout'] >= 500


@pytest.mark.parametrize('release', RELEASES)
def test_every_node_has_its_settings(ros, release):
    _, settings = _settings(release)
    ros(release)
    names = set(Started().names()) - {'lifecycle_manager_navigation'}
    assert names <= set(settings) and 'loopback_simulator' not in settings


_PATH, _SMOOTH = ('controller_server', 'ros__parameters', 'FollowPath'), ('velocity_smoother', 'ros__parameters')
SLOWER = {'humble': {}, 'jazzy': {_PATH + ('vx_max',): (0.5, 0.3), _PATH + ('vx_min',): (-0.35, -0.3),
                                  _SMOOTH + ('max_velocity',): ([0.5, 0.0, 2.0], [0.3, 0.0, 2.0]), _SMOOTH + ('min_velocity',): ([-0.5, 0.0, -2.0], [-0.3, 0.0, -2.0])}}


@pytest.mark.parametrize('release', RELEASES)
def test_the_robot_drives_no_faster_than_the_real_one(release):
    """0.3 m/s: the TurtleBot 4 drives 0.31 in its normal mode, the TurtleBot 3 Waffle 0.26. At 0.5 m/s SLAM ended 0.9 to 2.0 m off after 30 m."""
    s = _settings(release)[1]
    path, smooth = s['controller_server']['ros__parameters']['FollowPath'], s['velocity_smoother']['ros__parameters']
    assert max(path.get('vx_max', 0), path.get('max_vel_x', 0), smooth['max_velocity'][0], -smooth['min_velocity'][0], -path.get('vx_min', 0)) <= 0.3


@pytest.mark.parametrize('release', RELEASES)
def test_the_settings_are_the_stock_ones_plus_the_marked_changes(release):
    """Against the installed Nav2, when it is the version the file was made from."""
    text, settings = _settings(release)
    made_from = re.search(r'nav2_params\.yaml of Nav2 ([\d.]+)', text).group(1)
    try:
        share = get_package_share_directory('nav2_bringup')
    except PackageNotFoundError:
        pytest.skip('the stock settings are not installed here')
    version = ET.parse(os.path.join(share, 'package.xml')).getroot().findtext('version')
    if os.environ.get('ROS_DISTRO') != release or version != made_from:
        pytest.skip('Nav2 %s is installed here, the file is made from %s' % (version, made_from))
    with open(os.path.join(share, 'params', 'nav2_params.yaml'), encoding='utf-8') as f:
        stock = yaml.safe_load(f)

    def flat(value, path=()):
        if not isinstance(value, dict):
            return {path: value}
        return {k: v for key, item in value.items() for k, v in flat(item, path + (key,)).items()}
    stock.pop('loopback_simulator', None)
    old, new = flat(stock), flat(settings)
    changed = {p: (old.get(p), new.get(p)) for p in old.keys() | new.keys() if old.get(p) != new.get(p)}
    costmap = ('global_costmap', 'global_costmap', 'ros__parameters')
    bases = [p for p, v in changed.items() if v == ('base_footprint', 'base_link')]
    static_layer = [p for p, v in changed.items() if p[:4] == costmap + ('static_layer',) and v[1] is None]     # its own block
    assert bases and static_layer
    assert {p: v for p, v in changed.items() if p not in bases + static_layer} == {
        costmap + ('rolling_window',): (None, True), costmap + ('width',): (None, 100), costmap + ('height',): (None, 100),
        ('bt_navigator', 'ros__parameters', 'default_server_timeout'): (20, 1000), **SLOWER[release],
        costmap + ('resolution',): (0.05, 0.1), costmap + ('track_unknown_space',): (True, False),
        costmap + ('plugins',): (['static_layer', 'obstacle_layer', 'inflation_layer'], ['obstacle_layer', 'inflation_layer'])}


# ------------------------------------------------------------------ against what is installed here

def test_the_real_rosbridge_and_slam_take_these_arguments(ros):
    """An include does not complain about an argument name the other file doesn't have: read what its node gets."""
    release = os.environ.get('ROS_DISTRO', '')
    if release not in RELEASES:
        pytest.skip('Humble or Jazzy')
    ros(release, real=True)
    s = Started(rosbridge_port='9191')
    bridge = s.nodes['rosbridge_websocket']['params']
    assert str(bridge['port']) == '9191' and bridge['address'] == '127.0.0.1'
    assert bridge['send_action_goals_in_new_thread'] in (True, 'true')
    assert bridge['call_services_in_new_thread'] in (True, 'true')
    assert s.events == []                               # autostart:=false reached slam_toolbox's launch file: no ChangeState event
    slam = s.nodes['sync_slam_toolbox_node']
    assert slam['params']['use_sim_time'] is True
    with open(get_package_share_directory('slam_toolbox') + '/config/mapper_params_online_sync.yaml', encoding='utf-8') as f:
        stock = yaml.safe_load(f)['slam_toolbox']['ros__parameters']
    assert stock['base_frame'] == 'base_footprint' and stock['use_response_expansion'] is True      # both still have these names
    with open(slam['files'][0], encoding='utf-8') as f:
        assert yaml.safe_load(f)['slam_toolbox']['ros__parameters'] == dict(stock, base_frame='base_link', use_response_expansion=False)


def test_the_installed_nav2_has_these_components():
    from ament_index_python import get_resource
    release = os.environ.get('ROS_DISTRO', '')
    module = _module()
    if release not in module.NAV2:
        pytest.skip('Humble or Jazzy')
    for package, plugin, name, _ in module.NAV2[release] + module.LOCALIZATION:
        try:
            registered = get_resource('rclcpp_components', package)[0]
        except LookupError:
            pytest.skip('%s is not installed here' % package)
        assert plugin in [line.split(';')[0] for line in registered.splitlines()], name


# ------------------------------------------------------------------ the package

def _code(path):
    """The file without its comments and docstrings."""
    with open(path, encoding='utf-8') as f:
        text = f.read()
    if path.endswith('.py'):
        tokens = [t for t in tokenize.generate_tokens(io.StringIO(text).readline) if t.type != tokenize.COMMENT]
        keep = [t for i, t in enumerate(tokens) if not (
            t.type == tokenize.STRING and t.string.lstrip('rbuRBU').startswith(('"""', "'''")) and (
                i == 0 or tokens[i - 1].type in (tokenize.NEWLINE, tokenize.INDENT, tokenize.NL, tokenize.DEDENT)))]
        return '\n'.join(t.string for t in keep)
    if path.endswith(('.xml', '.urdf')):
        return re.sub(r'<!--.*?-->', '', text, flags=re.S)
    return re.sub(r'#.*', '', text)


def test_nothing_in_the_package_uses_nav2_bringup():
    files = [os.path.join(PKG, 'CMakeLists.txt'), os.path.join(PKG, 'package.xml')]
    for folder in ('launch', 'config', 'xparo'):
        for root, _, names in os.walk(os.path.join(PKG, folder)):
            files += [os.path.join(root, n) for n in names if n.endswith(('.py', '.xml', '.yaml', '.rviz', '.sh'))]
    assert LAUNCH in files
    assert [f for f in files if re.search('nav2_bringup|gazebo_ros|ros_gz', _code(f))] == []
    assert 'xparo_open_browser' in _code(os.path.join(PKG, 'launch', 'xparo_launch.py'))      # _code keeps the code


def test_the_turtlebot3_that_comes_with_xparo_arrives_whole_in_the_world(ros):
    """Nav2's own URDF of it names meshes that are not there (Humble: in Gazebo's turtlebot3_gazebo; Jazzy: in another
    folder), and the World then draws an invisible robot. Read here as the robot sends it to the website."""
    from xparo.urdf_sync import Packages, build_bundle
    with open(os.path.join(PKG, 'README.md'), encoding='utf-8') as f:
        named = set(re.findall(r'urdf:=(package://xparo/\S+)', f.read()))
    assert named == {'package://xparo/models/turtlebot3_waffle/turtlebot3_waffle.urdf'}
    ros('humble')
    text = Started(urdf=named.pop()).nodes['robot_state_publisher']['params']['robot_description']
    bundle = build_bundle(text, Packages())
    assert bundle.left_out == [] and bundle.name == 'turtlebot3_waffle'
    assert sorted(os.path.basename(f) for f in bundle.files) == ['lds.dae', 'r200.dae', 'tire.dae', 'turtlebot3_waffle.urdf', 'waffle_base.dae']
    # by these names the website knows a TurtleBot 3 and gives it the lidar and the IMU that its URDF does not have
    links = {link.get('name') for link in ET.fromstring(text).iter('link')}
    assert {'base_link', 'base_scan', 'imu_link', 'wheel_left_link', 'wheel_right_link'} <= links
    with open(os.path.join(PKG, 'CMakeLists.txt'), encoding='utf-8') as f:
        assert re.search(r'install\(DIRECTORY\s+models\s+DESTINATION share/\$\{PROJECT_NAME\}/', f.read())
    with open(os.path.join(PKG, 'models', 'turtlebot3_waffle', 'LICENSE'), encoding='utf-8') as f:
        assert 'Apache License' in f.read(200)
    licences = [e.text for e in ET.parse(os.path.join(PKG, 'package.xml')).getroot().findall('license')]
    assert licences == ['MIT', 'Apache-2.0']


def test_package_xml_lists_what_the_launch_file_needs_and_a_robot_does_not_get_it():
    """rosdep installs them only with XPARO_WORLD=1: xparo's Update (ota.py) runs rosdep on every robot, and 600 MB of
    Nav2 must not come with an update."""
    root = ET.parse(os.path.join(PKG, 'package.xml')).getroot()
    depends = {d.text: d.get('condition') for d in root if d.tag.endswith('depend')}
    world = {name for name, condition in depends.items() if condition}
    assert {depends[name] for name in world} == {'$XPARO_WORLD == 1'}
    assert world == {'rosbridge_server', 'robot_state_publisher', 'slam_toolbox', 'navigation2', 'rviz2'}
    assert 'nav2_bringup' not in depends


def test_the_nodes_import_without_nav2():
    """Nav2 and rosbridge are for the launch file; no module of the package may import them when it is imported."""
    for root, _, names in os.walk(os.path.join(PKG, 'xparo')):
        for name in names:
            if name.endswith('.py'):
                with open(os.path.join(root, name), encoding='utf-8') as f:
                    top = [line for line in f if re.match(r'(from|import)\s+(nav2_|slam_toolbox|rosbridge)', line)]
                assert top == [], os.path.join(root, name)


def test_the_rviz_layout_follows_the_robot_on_the_map():
    with open(os.path.join(CONFIG, 'world_nav2.rviz'), encoding='utf-8') as f:
        layout = yaml.safe_load(f)
    manager = layout['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'map'
    assert manager['Views']['Current']['Target Frame'] == 'base_link'       # World's map does not start the robot at 0, 0
    topics = str(manager['Displays'])
    for topic in ('/map', '/scan', '/plan', '/global_costmap/costmap', '/local_costmap/costmap', '/robot_description'):
        assert topic in topics, topic
