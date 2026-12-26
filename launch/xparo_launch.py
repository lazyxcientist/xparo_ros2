import os
import re
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression

from xparo.rosbag_control import load_rosbag_config, RECORDER_SERVICES_AVAILABLE, RECORDER_SERVICES_MISSING

ROS_DISTRO = os.environ.get("ROS_DISTRO", "").lower()


def _derive_source_folder(install_share_dir, subfolder):
    """Bidirectional file sync: a "local" launch (this exact machine, developing
    against a local Django server -- xparo_environment's own existing
    meaning) means custom_behaviors/custom_envs content should land in the
    real, git-tracked SOURCE tree the owner actually hand-edits, not only
    ever in the colcon-generated install tree nobody is meant to touch by
    hand -- that's the whole point of this feature; syncing changes into a
    location the user never edits or commits doesn't help them at all.

    install_share_dir is get_package_share_directory('xparo')'s own
    result (.../<ws>/install/xparo/share/xparo); this repo's own actual,
    observed colcon workspace layout (ros_packages/{src,build,install,log}/)
    means the equivalent source path is 4 directories up, then down into
    src/xparo. Falls back to the install-tree path itself, never raises,
    if that doesn't hold (e.g. a real separate-machine production
    deployment with no source checkout present at all) -- this is a
    best-effort local-dev convenience, not something a real robot's boot
    should ever fail over.
    """
    install_root = os.path.dirname(os.path.dirname(os.path.dirname(install_share_dir)))
    workspace_root = os.path.dirname(install_root)
    source_package_dir = os.path.join(workspace_root, 'src', 'xparo')
    if os.path.isdir(source_package_dir):
        return os.path.join(source_package_dir, subfolder)
    return os.path.join(install_share_dir, subfolder)


def _rosbag_record_topic_args(custom_behaviors_folder_path):
    """Builds the topic-selection portion of `ros2 bag record`'s command
    line from whatever config was last synced from the dashboard (Sensors
    Database page -> apps/analytics/data_analyis.py's EDIT_rosbag_config
    -> engine.py's sync_rosbag_config -> persisted here). This can only
    ever reflect this robot's *next* launch, never an already-running
    recorder -- `ros2 bag record`'s topic list is a process launch
    argument, not something re-appliable at runtime the way
    RosbagControl's own Record/Stop/Resume service calls are.

    Returns a single string to splice into the same bash -c command this
    file already builds (matching --start-paused/--storage/etc.'s own
    plain-string-concatenation style just below).
    """
    config = load_rosbag_config(custom_behaviors_folder_path)
    if config['record_all']:
        ignore = [t for t in (config['ignore_topics'] or []) if t]
        if not ignore:
            return '-a'
        # `ros2 bag record -a --exclude '<regex>'` -- exact-topic-name
        # alternation, anchored so e.g. "/tf" doesn't also swallow
        # "/tf_static".
        pattern = '|'.join(f'^{re.escape(t)}$' for t in ignore)
        return f"-a --exclude '{pattern}'"
    include = [t for t in (config['include_topics'] or []) if t]
    if not include:
        # Nothing explicitly selected -- fall back to recording
        # everything rather than silently writing an empty bag forever,
        # which would look identical to "recording is broken" from the
        # Sensors Database page.
        return '-a'
    return ' '.join(include)


def generate_launch_description():
    # "xparo_ros" is the node's executable name (see the Node(executable=...)
    # below), not the package name -- get_package_share_directory needs the
    # actual ROS2 package name from package.xml/CMakeLists.txt's project(),
    # which is "xparo". Was wrong here since before this session; only
    # surfaced now because nothing had actually run `ros2 launch` against a
    # real colcon build before.
    current_dir = get_package_share_directory("xparo")


    xparo_project_id =                  LaunchConfiguration('xparo_project_id',                     default="")
    # XPARO_SECRET_KEY (environment) when xparo_secret_key:= isn't given: keeps the key off the command line,
    # where `ps` and the shell history show it (the node gets its parameters through a launch_params file)
    xparo_secret_key =                  LaunchConfiguration('xparo_secret_key',                     default=EnvironmentVariable('XPARO_SECRET_KEY', default_value=''))
    xparo_connection_type =             LaunchConfiguration('xparo_connection_type',                default="websocket")
    # "production" (xparo.in) or "local" (127.0.0.1:8000, for developing
    # against a local Django server) -- see transports/django_ws.py's
    # DEFAULT_ENVIRONMENT.
    xparo_environment =                 LaunchConfiguration('xparo_environment',                    default="production")
    # Which Task stages (apps/analytics/models.py's TaskStageChoices) this
    # robot is allowed to run: "development" (any stage), "testing"
    # (testing/review/production), "review" (review/production), or
    # "production" (production only) -- see run_task.py's
    # ALLOWED_TASK_STAGES for the actual cascade table this feeds. Defaults
    # to "production", the most restrictive, matching xparo_environment's
    # own safety-first default just above -- an unconfigured robot should
    # refuse to run anything but production-ready tasks, not silently run
    # whatever's still being iterated on in development.
    xparo_stage =                       LaunchConfiguration('xparo_stage',                          default="production")
    xparo_behavior_path =               LaunchConfiguration('xparo_behavior_path',                  default=os.path.join(current_dir,'config','default.xml'))
    xparo_file_path =                   LaunchConfiguration('xparo_file_path',                      default=os.path.join(current_dir,'config','default.yaml'))
    xparo_env_path =                    LaunchConfiguration('xparo_env_path',                       default=os.path.join(current_dir,'config','default.env'))
    xparo_local_env_path =              LaunchConfiguration('xparo_local_env_path',                 default=os.path.join(current_dir, 'config', 'default.env'))
    xparo_properties_path =             LaunchConfiguration('xparo_properties_path',                default=os.path.join(current_dir,'properties','properties.txt'))
    # Bidirectional file sync -- xparo_environment=="local" (developing
    # against a local Django server, this exact machine/checkout) means
    # synced custom_behaviors/custom_envs content should land in the real
    # source tree the owner actually hand-edits and git-commits, not only
    # ever the colcon install tree; "production" (a real, possibly
    # separate-machine deployment) keeps the existing install-tree
    # default unchanged. See _derive_source_folder's own docstring for
    # the path derivation and its safe fallback.
    _install_custom_behaviors_dir = os.path.join(current_dir, 'custom_behaviors')
    _source_custom_behaviors_dir = _derive_source_folder(current_dir, 'custom_behaviors')
    _install_custom_evns_dir = os.path.join(current_dir, 'custom_envs')
    _source_custom_evns_dir = _derive_source_folder(current_dir, 'custom_envs')

    xparo_custom_behaviors_folder_path= LaunchConfiguration('xparo_custom_behaviors_folder_path',   default=PythonExpression([
        '"', _source_custom_behaviors_dir, '" if "', xparo_environment, '" == "local" else "', _install_custom_behaviors_dir, '"',
    ]))
    xparo_custom_files_folder_path =    LaunchConfiguration('xparo_custom_files_folder_path',       default=os.path.join(current_dir,'custom_files'))
    xparo_custom_evns_folder_path =     LaunchConfiguration('xparo_custom_evns_folder_path',        default=PythonExpression([
        '"', _source_custom_evns_dir, '" if "', xparo_environment, '" == "local" else "', _install_custom_evns_dir, '"',
    ]))
    record_bags =                       LaunchConfiguration('record_bags',                          default=False)
    # Must be shared between the xparo_ros node and the rosbag2 recorder
    # process below -- RosbagControl (rosbag_control.py) opens sessions
    # under this exact path via the Record service, so both sides need to
    # agree on it. Declared as its own launch arg (rather than left to
    # xparo_ros.py's internal per-project default) specifically so that
    # agreement is guaranteed rather than coincidental.
    bag_dir =                           LaunchConfiguration('BAG_DIR',                               default=os.path.join(current_dir,'ros_bags'))
    # "django_ws" (networked robots) or "tethered_tcp" (a physically-
    # tethered ROV with no path to Django) -- see
    # transports/tethered_tcp.py's module docstring.
    xparo_transport =                   LaunchConfiguration('xparo_transport',                       default="django_ws")
    # Only read when xparo_transport=="tethered_tcp" -- path to a copy of
    # config/tethered_channels.yaml with this deployment's actual
    # host/port pairs. Empty default falls back to loopback test values.
    tethered_channels_config_path =     LaunchConfiguration('tethered_channels_config_path',         default="")
    # Ads Center: "native" (xparo's own always-on-top player), "xpshell"
    # (XP-shell's Kivy player over ROS 2) or "off". See xparo/ads/backends/.
    xparo_ads_display =                 LaunchConfiguration('xparo_ads_display',                     default="native")
    # The robot model on the website: "auto" (the URDF robot_state_publisher
    # publishes on /robot_description, sent when new or changed);
    # off / false / none / 0 or empty = off. A .urdf / .xacro path or
    # package://pkg/path still works. See xparo/urdf_sync.py.
    xparo_urdf =                        LaunchConfiguration('xparo_urdf',                            default="auto")
    xparo_urdf_args =                   LaunchConfiguration('xparo_urdf_args',                       default="")
    xparo_robot_description_topic =     LaunchConfiguration('xparo_robot_description_topic',         default="/robot_description")
    # Sim mode, XPARO World as the simulator (xparo/sim_link.py): "auto"
    # (robot_state_publisher runs on sim time), "true" or "false". Passed to
    # the node as xparo_sim, NEVER as its own use_sim_time: the xparo node
    # stays on wall time (its timers would stop without /clock).
    use_sim_time =                      LaunchConfiguration('use_sim_time',                          default="auto")
    xparo_open_browser =                LaunchConfiguration('xparo_open_browser',                    default="auto")
    xparo_task =                        LaunchConfiguration('xparo_task',                            default="")
    # (OW2) make_it_offline:=true: the World link asks for &offline=1 (the page
    # downloads the map around the spawn, then goes Private). Passed to the
    # node as xparo_make_it_offline.
    make_it_offline =                   LaunchConfiguration('make_it_offline',                       default="false")


    ####################################




    return LaunchDescription([
            ######################################
            #### parameters
            DeclareLaunchArgument('xparo_project_id',                   default_value=xparo_project_id,                 description='your project key'),
            DeclareLaunchArgument('xparo_secret_key',                   default_value=xparo_secret_key,                 description='your genrated secret key'),
            DeclareLaunchArgument('xparo_connection_type',              default_value=xparo_connection_type,            description='websocket or restframework connection'),
            DeclareLaunchArgument('xparo_environment',                  default_value=xparo_environment,                description='"production" (xparo.in) or "local" (127.0.0.1:8000)'),
            DeclareLaunchArgument('xparo_stage',                        default_value=xparo_stage,                      description='"development", "testing", "review", or "production" -- which Task stages this robot may run'),
            DeclareLaunchArgument('xparo_behavior_path',                default_value=xparo_behavior_path,              description='path for AUTO-genrated behaviour tree.'),
            DeclareLaunchArgument('xparo_file_path',                    default_value=xparo_file_path,                  description='path for AUTO-genrated file'),
            DeclareLaunchArgument('xparo_env_path',                     default_value=xparo_env_path,                   description='path for AUTO-genrated env/blackbord'),
            DeclareLaunchArgument('xparo_local_env_path',               default_value=xparo_local_env_path,             description='path for your local .env file, which you can change from server.'),
            DeclareLaunchArgument('xparo_properties_path',              default_value=xparo_properties_path,            description='path for AUTO-genrated properties'),
            DeclareLaunchArgument('xparo_custom_behaviors_folder_path', default_value=xparo_custom_behaviors_folder_path,description='path where your all custom behaviour trees are saved'),
            DeclareLaunchArgument('xparo_custom_files_folder_path',     default_value=xparo_custom_files_folder_path,   description='path where your all custom files are saved'),
            DeclareLaunchArgument('xparo_custom_evns_folder_path',      default_value=xparo_custom_evns_folder_path,    description='path where your all custom evns are saved'),
            DeclareLaunchArgument('record_bags',                        default_value=record_bags,                      description='record ros bag or not.'),
            DeclareLaunchArgument('BAG_DIR',                            default_value=bag_dir,                          description='where rosbag sessions are written; shared with the rosbag2 recorder process.'),
            DeclareLaunchArgument('xparo_transport',                    default_value=xparo_transport,                  description='"django_ws" or "tethered_tcp"'),
            DeclareLaunchArgument('tethered_channels_config_path',      default_value=tethered_channels_config_path,    description='path to a tethered_channels.yaml, only used when xparo_transport=="tethered_tcp"'),
            DeclareLaunchArgument('xparo_ads_display',                  default_value=xparo_ads_display,                description='who shows Ads Center ads: "native" (xparo\'s own player), "xpshell" (XP-shell over ROS 2) or "off"'),
            DeclareLaunchArgument('xparo_urdf',                         default_value=xparo_urdf,                       description='your robot model, sent to the project when new or changed: "auto" = the URDF robot_state_publisher publishes on /robot_description; off = never'),
            DeclareLaunchArgument('xparo_urdf_args',                    default_value=xparo_urdf_args,                  description='xacro arguments when xparo_urdf names a .xacro file: "name:=value ..."'),
            DeclareLaunchArgument('xparo_robot_description_topic',      default_value=xparo_robot_description_topic,    description='where robot_state_publisher publishes the URDF (a namespaced robot: /<ns>/robot_description)'),
            DeclareLaunchArgument('use_sim_time',                       default_value=use_sim_time,                     description='"true": a simulation with XPARO World as the simulator (opens its page once); "auto": when robot_state_publisher runs on sim time; "false": never. The xparo node itself stays on wall time'),
            DeclareLaunchArgument('xparo_open_browser',                 default_value=xparo_open_browser,               description='in sim mode: "auto" opens the XPARO World link in a browser when there is a desktop; "false" only prints it'),
            DeclareLaunchArgument('xparo_task',                         default_value=xparo_task,                       description='in sim mode: the task the XPARO World page preselects (optional)'),
            DeclareLaunchArgument('make_it_offline',                    default_value=make_it_offline,                  description='"true": the XPARO World page is never in Live (it opens Private, the project room) and downloads the map around the robot\'s spawn into the browser for offline use on its first load; later loads use the kept map. Default "false"'),



            ###############################################
            Node(
                package='xparo',
                executable='xparo_ros',
                name='xparo_ros',
                parameters=[{
                            'xparo_project_id':                     xparo_project_id,
                            'xparo_secret_key':                     xparo_secret_key,
                            'xparo_connection_type':                xparo_connection_type,
                            'xparo_environment':                    xparo_environment,
                            'xparo_stage':                           xparo_stage,
                            'xparo_behavior_path':                  xparo_behavior_path,
                            'xparo_file_path':                      xparo_file_path,
                            'xparo_env_path':                       xparo_env_path,
                            'xparo_local_env_path':                 xparo_local_env_path,
                            'xparo_properties_path':                xparo_properties_path,
                            'xparo_custom_behaviors_folder_path':   xparo_custom_behaviors_folder_path,
                            'xparo_custom_files_folder_path':       xparo_custom_files_folder_path,
                            'xparo_custom_evns_folder_path':        xparo_custom_evns_folder_path,
                            'record_bags':                          record_bags,
                            'BAG_DIR':                               bag_dir,
                            'xparo_transport':                      xparo_transport,
                            'tethered_channels_config_path':        tethered_channels_config_path,
                            # value_type=str: launch YAML-parses values, so a plain `off` arrived as the
                            # bool False and the node crash-looped on the parameter type (every distro)
                            'xparo_ads_display':                    ParameterValue(xparo_ads_display, value_type=str),
                            # value_type=str like xparo_ads_display: xparo_urdf:=off
                            # (or false / true / 0) arrived as a YAML bool or int
                            # and crash-looped the node too (WF1 F1)
                            'xparo_urdf':                           ParameterValue(xparo_urdf, value_type=str),
                            'xparo_urdf_args':                      ParameterValue(xparo_urdf_args, value_type=str),
                            'xparo_robot_description_topic':        ParameterValue(xparo_robot_description_topic, value_type=str),
                            # the launch's use_sim_time, as xparo_sim: never the
                            # node's own use_sim_time (see sim_link.py)
                            'xparo_sim':                            ParameterValue(use_sim_time, value_type=str),
                            'xparo_open_browser':                   ParameterValue(xparo_open_browser, value_type=str),
                            'xparo_task':                           ParameterValue(xparo_task, value_type=str),
                            # value_type=str: make_it_offline:=true arrives as a YAML bool otherwise
                            'xparo_make_it_offline':                ParameterValue(make_it_offline, value_type=str),

                            }],
                output='screen',
                # Start it again if it ever exits on its own (a crash, a
                # kill): a robot at a client site has to come back without
                # a visit. Ctrl+C / `ros2 launch` shutting down still stops
                # it, and an OTA update restarts in place without exiting
                # (ota.py), so neither triggers this.
                respawn=True,
                respawn_delay=5.0),
            ###############################################

            # rosbag2's own recorder process -- RosbagControl
            # (rosbag_control.py, held by the xparo_ros node above) drives
            # it entirely through its service interface (Record/Stop/
            # Resume/IsPaused/IsDiscoveryRunning), the same interface any
            # `ros2 bag record` process exposes regardless of how it's
            # invoked. Only started when record_bags:=true.
            #
            # --start-paused: confirmed empirically that the recorder
            # always auto-opens a session at its own launch (there's no
            # way to have it start fully idle) -- RosbagControl closes this
            # one out as its first action (see rosbag_control.py's
            # __init__) before ever opening a real, timestamped session via
            # the Record service, so --start-paused just avoids wasting a
            # few seconds of real topic data into a throwaway boot file in
            # the meantime.
            #
            # No --max-bag-size / --max-bag-duration: single-mcap-file-per-
            # session mode (matches tethered_module's rosbag_node.py, which
            # this control logic was ported from) -- see rosbag_control.py's
            # module docstring for the durability tradeoff this implies and
            # how --compression-mode file/--compression-format zstd
            # (kept from xparo's own prior defaults) partially offsets it.
            #
            # -o's boot_session_$(date ...) suffix must be a literal shell
            # command substitution (run via `bash -c`, not a launch-time
            # Substitution) so it re-expands to a fresh, unique path on
            # every respawn -- otherwise a respawn would always try to
            # reuse the exact same boot-session directory as the previous
            # run and `ros2 bag record` refuses to write into one that
            # already exists, permanently breaking respawn recovery after
            # the very first crash. bag_dir itself IS a launch-time
            # Substitution (a LaunchConfiguration, possibly CLI-overridden)
            # so it's resolved once, up front, and concatenated in as a
            # plain string alongside the still-literal $(date ...) part.
            # Not on Foxy, Humble or Kilted: xparo could not drive the recorder
            # there (no recorder services), so it would sit paused forever.
            *([] if RECORDER_SERVICES_AVAILABLE else [
                LogInfo(condition=IfCondition(record_bags),
                        msg=RECORDER_SERVICES_MISSING + ' record_bags:=true starts no recorder on this ROS 2.')]),
            ExecuteProcess(
                condition=IfCondition(record_bags if RECORDER_SERVICES_AVAILABLE else 'false'),
                cmd=['bash', '-c', [
                    # Reads whatever topic-selection config was last
                    # synced from the dashboard, from the *default*
                    # custom_behaviors_folder_path -- like current_dir
                    # above, this doesn't account for a CLI override of
                    # xparo_custom_behaviors_folder_path itself (a
                    # LaunchConfiguration substitution, not a concrete
                    # value yet at this point in generate_launch_description,
                    # and not worth the extra complexity to resolve early
                    # for what would be a rare override of an already-rare
                    # override).
                    f'ros2 bag record {_rosbag_record_topic_args(os.path.join(current_dir, "custom_behaviors"))} -o ', bag_dir,
                    '/boot_session_$(date +%Y%m%d_%H%M%S)'
                    ' --start-paused --storage mcap'
                    ' --compression-mode file --compression-format zstd',
                ]],
                output='screen',
                respawn=True,
                respawn_delay=2.0,
                name='rosbag2_recorder_process',
            ),
            ###############################################


    ])
