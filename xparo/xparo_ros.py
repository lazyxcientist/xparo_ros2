#!/usr/bin/env python3
import sys

# print() throughout this process (here, engine.py, database.py,
# transports/django_ws.py, ...) is how an operator running via `ros2 run`/
# `ros2 launch` sees live connection status -- but Python fully
# block-buffers stdout whenever it isn't a TTY, which is exactly what both
# of those wrap it in (a pipe, to prefix each line with the node name).
# Without this, real, successful output (connection banner, credential
# issuance, synced project data) can sit invisible in the buffer for a
# very long time, looking indistinguishable from a genuine hang -- this is
# not hypothetical, it's exactly what made a real ros2 launch run look
# stuck for tens of seconds despite the node having already connected
# successfully. Reconfiguring here, once, at the real process entry point,
# fixes it process-wide regardless of which module the print() is in.
for _stream in (sys.stdout, sys.stderr):
    # not every stdout is a TextIOWrapper: pytest < 5 (Ubuntu 20.04's python3-pytest, so ROS 2 Foxy) swaps in one
    # without reconfigure(), and importing this module failed there (XA1 matrix)
    if hasattr(_stream, 'reconfigure'):
        _stream.reconfigure(line_buffering=True)

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Joy
from ament_index_python.packages import get_package_share_directory
import json
import os
import yaml
from datetime import datetime


from xparo.engine import Engine
from xparo.task_call import TaskCallOffer
from xparo.rosbag_control import RosbagControl, load_rosbag_config, RECORDER_SERVICES_AVAILABLE, RECORDER_SERVICES_MISSING
from xparo.diagnostics_aggregator import DiagnosticsAggregator
from xparo.rosout_watcher import RosoutWatcher
from xparo.health import ProblemTracker
from xparo.engine import HEALTH_FLUSH_SEC
from xparo.bt_engine import task_sync
from xparo.node_params import declare_identity_parameter, declare_launch_parameter, declare_secret_parameter, declare_text_parameter
from xparo.sim_link import keep_wall_time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus

SELF_DIAGNOSTICS_PERIOD_SEC = 1.0
_DIAG_LEVELS = {'ok': DiagnosticStatus.OK, 'warn': DiagnosticStatus.WARN,
                'error': DiagnosticStatus.ERROR, 'stale': DiagnosticStatus.STALE}
from xparo.bt_engine.executor import BehaviorTreeExecutor

try:
    from nav2_msgs.msg import BehaviorTreeLog
    NAV2_AVAILABLE = True
except ImportError:
    print("[WARN] nav2_msgs not available. Subscriber will not start.")
    NAV2_AVAILABLE = False



base_path_for_package = get_package_share_directory('xparo')


class Xparo(Node):
    def __init__(self):
        super().__init__("xparo")
        # The xparo node runs on wall time, always: its timers (diagnostics,
        # health, rosbag control) would stop without /clock. A use_sim_time
        # that reached it anyway (a parent launch's SetParameter) is put back
        # and taken as sim mode below -- see sim_link.py.
        sim_time_was_set = keep_wall_time(self, self.get_logger().info)
        ################################################
        ########## for production purpose only #########
        try:
            with open(os.path.expanduser("~/xparo_config.json"), 'r') as file:
              xparo_config = json.load(file)
            self.get_logger().warning("ALERT: xparo_config.json file found in home directory. Using it for configuration.")
            self.get_logger().warning("we you are not in production mode. then delete the ~/xparo_config.json file.")
        except:
          xparo_config={}
        # xparo_config.get("", "")
        ################################################
        ## parameters
        # Identity parameters are read-only and the secret key is not kept
        # on the parameter server at all -- see node_params.py.
        self.xparo_project_id = declare_identity_parameter(self, "xparo_project_id", xparo_config.get("xparo_project_id", ""))
        self.xparo_secret_key = declare_secret_parameter(self, "xparo_secret_key", xparo_config.get("xparo_secret_key", ""))
        self.xparo_connection_type = declare_identity_parameter(self, "xparo_connection_type", xparo_config.get("xparo_connection_type", "websocket"))
        # "production" (xparo.in, https/wss) or "local" (127.0.0.1:8000,
        # http/ws, for developing against a local Django server). Defaults
        # to production -- a real robot that never sets this now reaches
        # the real server instead of a dev sandbox that doesn't exist for
        # it (see transports/django_ws.py's DEFAULT_ENVIRONMENT for the old
        # hardcoded `local = True` this replaces).
        self.xparo_environment = declare_identity_parameter(self, "xparo_environment", xparo_config.get("xparo_environment", "production"))
        # Which Task stages (apps/analytics/models.py's TaskStageChoices,
        # outer repo) this robot may run a RUN_TASK dispatch for -- see
        # bt_engine/run_task.py's ALLOWED_TASK_STAGES for the actual
        # cascade. Defaults to "production", matching xparo_environment's
        # own safety-first default just above.
        self.xparo_stage = declare_identity_parameter(self, "xparo_stage", xparo_config.get("xparo_stage", "production"))
        self.xparo_folder = declare_identity_parameter(self, "xparo_folder", base_path_for_package)
        self.xparo_behavior_path = declare_launch_parameter(self, "xparo_behavior_path",os.path.join(self.xparo_folder,'config','default.xml'))
        self.xparo_file_path = declare_launch_parameter(self, "xparo_file_path",os.path.join(self.xparo_folder,'config','default.txt'))
        self.xparo_env_path = declare_launch_parameter(self, "xparo_env_path",os.path.join(self.xparo_folder,'config','default.env'))
        self.xparo_local_env_path = declare_launch_parameter(self, "xparo_local_env_path",os.path.join(self.xparo_folder,'config','local.env'))
        self.xparo_properties_path = declare_launch_parameter(self, "xparo_properties_path",os.path.join(self.xparo_folder,'config',"properties.txt"))
        self.xparo_custom_behaviors_folder_path = declare_launch_parameter(self, "xparo_custom_behaviors_folder_path",os.path.join(self.xparo_folder,'custom_behaviors'))
        self.xparo_custom_files_folder_path = declare_launch_parameter(self, "xparo_custom_files_folder_path",os.path.join(self.xparo_folder,'custom_files'))
        self.xparo_custom_evns_folder_path = declare_launch_parameter(self, "xparo_custom_evns_folder_path",os.path.join(self.xparo_folder,'custom_envs'))
        self.record_bags = declare_launch_parameter(self, "record_bags",False)
        self.BAG_DIR = declare_launch_parameter(self, "BAG_DIR",os.path.join(self.xparo_folder,"xparo",self.xparo_project_id,'ros_bags'))
        # "django_ws" (networked robots, against the Django backend -- the
        # only option before Phase 4) or "tethered_tcp" (a physically-
        # tethered ROV with no path to Django at all). See
        # transports/tethered_tcp.py's module docstring.
        self.xparo_transport = declare_launch_parameter(self, "xparo_transport", xparo_config.get("xparo_transport", "django_ws"))
        # Only read/relevant when xparo_transport=="tethered_tcp" -- path
        # to a copy of config/tethered_channels.yaml with this
        # deployment's actual RS-485<->Ethernet bridge host/port pairs.
        # Empty (default) means transports/tethered_tcp.py's own
        # DEFAULT_CHANNELS_CONFIG (loopback test values, not a real link).
        self.tethered_channels_config_path = declare_launch_parameter(
            self, "tethered_channels_config_path", xparo_config.get("tethered_channels_config_path", "")
        )
        self.tethered_channels_config = self._load_tethered_channels_config(self.tethered_channels_config_path)
        # Ads Center: who draws this robot's ads on its screen -- "native"
        # (xparo's own always-on-top player, for robots without XP-shell),
        # "xpshell" (hand them to XP-shell's Kivy player over ROS 2) or
        # "off". See xparo/ads/backends/.
        self.xparo_ads_display = declare_launch_parameter(
            self, "xparo_ads_display", xparo_config.get("xparo_ads_display", "native")
        )
        # The robot model on the website: "auto" (the default) sends the URDF
        # robot_state_publisher publishes on /robot_description when it is
        # new or changed; "" / off / false / none / 0 = off. A .urdf / .xacro
        # path or package://pkg/path still works. See urdf_sync.py.
        self.xparo_urdf = declare_text_parameter(self, "xparo_urdf", xparo_config.get("xparo_urdf", "auto"))
        # xacro arguments for an xparo_urdf .xacro path: 'name:=value ...'
        self.xparo_urdf_args = declare_text_parameter(
            self, "xparo_urdf_args", xparo_config.get("xparo_urdf_args", "")
        )
        # A namespaced robot's /<ns>/robot_description (`ros2 launch` has no
        # remap for it).
        self.xparo_robot_description_topic = declare_text_parameter(
            self, "xparo_robot_description_topic",
            xparo_config.get("xparo_robot_description_topic", "/robot_description"))
        # Sim mode, XPARO World as the simulator (sim_link.py): "auto" (when
        # robot_state_publisher runs on sim time), "true" or "false". The
        # launch's use_sim_time:= arrives here, never as this node's own
        # use_sim_time.
        self.xparo_sim = declare_text_parameter(self, "xparo_sim", xparo_config.get("xparo_sim", "auto"))
        if sim_time_was_set:
            self.xparo_sim = "true"
        # "auto": open the World link in a browser when there is a desktop;
        # "false": only print it.
        self.xparo_open_browser = declare_text_parameter(
            self, "xparo_open_browser", xparo_config.get("xparo_open_browser", "auto"))
        # Optional: the task the World page preselects.
        self.xparo_task = declare_text_parameter(self, "xparo_task", xparo_config.get("xparo_task", ""))
        # (OW2, LV1) the launch's make_it_offline:=true: the World page is
        # never in Live (it opens Private) and downloads the map around the
        # spawn on its first load (the link's &offline=1, and the heartbeat's
        # "make_it_offline").
        self.xparo_make_it_offline = declare_text_parameter(
            self, "xparo_make_it_offline", xparo_config.get("xparo_make_it_offline", "false"))


        self.ask_question = self.create_subscription(String, '/xparo/ask', self.ask_question_fun, 10)
        self.task_updates = self.create_subscription(String,'/xparo/task_updates',self.task_updates,10)
        self.bt_log = self.create_subscription(String,'/bt_xparo_log',self.live_updates,10)
        # Behaviour Tree redesign: local task execution -- publish
        # {"task_id": "...", "override_params": {...}} here (override_params
        # optional) to run an already-synced task (Engine.sync_custom_tasks)
        # directly on this robot, no Django round trip needed at trigger
        # time. Same naming convention as /xparo/ask, /xparo/task_updates.
        self.run_task_sub = self.create_subscription(String, '/xparo/run_task', self.run_task_topic_cb, 10)
        self.dash_send = self.create_publisher(String,"/xparo/response",10)
        # AI task calling (xparo/task_call.py): ask in plain words on
        # /xparo/ask_task; the task the AI picks (by its AI prompt) is
        # offered on /xparo/task_call and runs only on "call" sent to
        # /xparo/task_call_confirm within 15 s; "cancel" drops the offer.
        self.ask_task_sub = self.create_subscription(String, '/xparo/ask_task', self.ask_task_cb, 10)
        self.task_call_confirm_sub = self.create_subscription(String, '/xparo/task_call_confirm', self.task_call_confirm_cb, 10)
        self.task_call_pub = self.create_publisher(String, '/xparo/task_call', 10)
        # Phase 4 TELEOP -- remote_ops.handle_teleop publishes here via
        # Engine's joy_publish callback, below.
        self.joy_pub = self.create_publisher(Joy, '/joy', 10)


        if NAV2_AVAILABLE:
            try:
                self.subscription = self.create_subscription(
                    BehaviorTreeLog,
                    '/behavior_tree_log',
                    self.navigation_callback,
                    10
                )
                self.get_logger().info("Subscribed to /behavior_tree_log")
            except Exception as e:
                self.get_logger().error(f"Failed to subscribe: {e}")


        # files
        self.files = {'behavior'         : self.xparo_behavior_path,
                    'file'              : self.xparo_file_path,
                    'env'         : self.xparo_env_path,
                    'local_env'         : self.xparo_local_env_path,
                    'properties'   : self.xparo_properties_path,
                    'xparo_custom_behaviors_folder_path'   : self.xparo_custom_behaviors_folder_path,
                    'xparo_custom_files_folder_path'   : self.xparo_custom_files_folder_path,
                    'xparo_custom_evns_folder_path'   : self.xparo_custom_evns_folder_path,
                        }
        ####################
        
        # RosbagControl needs a live rclpy node to create clients/timers/etc
        # on (that's `self`, here) -- it can't be built inside Engine/
        # XP_Database/BlackboxOrchestrator, none of which are rclpy-aware
        # (Engine is usable standalone, outside ROS2 entirely -- see its
        # own __main__ block).
        #
        # Always constructed now, regardless of record_bags -- a real,
        # reported bug: record_bags used to gate this object's very
        # existence, so a robot launched without record_bags:=true (this
        # project's own default) had literally nothing watching
        # /rosbag2_recorder's services at all, even for a completely
        # separate `ros2 bag record` process the user started by hand.
        # Confirmed live: `ros2 bag record` exposes the exact same
        # /rosbag2_recorder/{record,stop,resume,is_paused,
        # is_discovery_running} service names regardless of who launches
        # it -- RosbagControl's own service clients were always capable of
        # driving/detecting ANY such recorder, they just never got built.
        # record_bags now only controls owns_launch_process below (whether
        # THIS launch file also started its own recorder subprocess that
        # needs its throwaway boot session force-closed) -- watching/
        # controlling whatever recorder actually exists is unconditional.
        #
        # start_mode/start_delay_seconds come from whatever was persisted
        # by a previous sync (Manage_Dash.py's rosbag_config, relayed via
        # engine.py's sync_rosbag_config) -- read here, before
        # RosbagControl exists, since its __init__ kicks off the boot
        # sequence immediately and can't wait for Engine's own
        # post-construction sync the way BT plugin config does.
        rosbag_config = load_rosbag_config(self.xparo_custom_behaviors_folder_path)
        if RECORDER_SERVICES_AVAILABLE:
            self.rosbag_control = RosbagControl(
                self, self.BAG_DIR,
                start_mode=rosbag_config['start_mode'],
                start_delay_seconds=rosbag_config['start_delay_seconds'],
                owns_launch_process=self.record_bags,
            )
        else:
            # Foxy, Humble and Kilted: no recorder services to
            # drive -- the node runs without recording control, the same
            # way a standalone Engine does (rosbag_control=None).
            self.rosbag_control = None
            self.get_logger().warning(RECORDER_SERVICES_MISSING)

        # Same ownership pattern as rosbag_control just above -- needs a
        # real Node to subscribe to /diagnostics on, so it's built here,
        # not inside Engine (which is usable standalone, outside ROS2
        # entirely). Engine reaches it the same way it already reaches
        # rosbag_control: getattr(self.bt_executor.node, ..., None).
        # One problem list for the Health & Errors popup, fed by both
        # /diagnostics (every node's status, xparo's own included -- see
        # _publish_self_diagnostics) and /rosout ERROR/FATAL lines.
        # Engine.flush_health sends what changed every HEALTH_FLUSH_SEC.
        self.problem_tracker = ProblemTracker()
        self.diagnostics_aggregator = DiagnosticsAggregator(self, tracker=self.problem_tracker)
        self.rosout_watcher = RosoutWatcher(self, self.problem_tracker)
        self.self_diagnostics_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.task_result_pub = self.create_publisher(String, '/xparo/task_result', 10)

        # record_bags and BAG_DIR must go in through the constructor, not be
        # set as post-construction attributes -- Engine.__init__ already
        # builds its XP_Database (and, if record_bags is True, starts the
        # BlackboxOrchestrator against whatever BAG_DIR it was given) before
        # returning, so setting either attribute afterward was a no-op:
        # bags either silently never recorded, or recorded to the wrong path.
        self.xparo_engine = Engine(self.xparo_secret_key,
                              self.xparo_project_id,
                              connection_type = self.xparo_connection_type,
                              record_bags = self.record_bags,
                              BAG_DIR = self.BAG_DIR,
                              environment = self.xparo_environment,
                              xparo_stage = self.xparo_stage,
                              rosbag_control = self.rosbag_control,
                              joy_publish = self._publish_joy,
                              xparo_transport = self.xparo_transport,
                              tethered_channels_config = self.tethered_channels_config)
        self.xparo_engine.call_message=self.call_message
        self.xparo_engine.files = self.files
        self.xparo_engine.on_task_event = self._on_task_event
        self.xparo_engine.task_call = TaskCallOffer(self.xparo_engine.run_task_from_topic, self._publish_task_call)
        # OTA updates (ota.py) end by restarting the node with the new code.
        self.restart_requested = False
        self.xparo_engine.restart_process = self._request_restart
        # Composable, owned by this node like self.rosbag_control above --
        # unlike that one, it needs the already-built xparo_engine (to call
        # add_live_update/add_task_history on), so it can only be
        # constructed here, after Engine exists, not passed into Engine's
        # own constructor the way rosbag_control is.
        self.bt_executor = BehaviorTreeExecutor(self, self.xparo_engine)
        self.xparo_engine.bt_executor = self.bt_executor
        # Load whatever plugin paths were persisted from a previous sync
        # (Phase 12) -- before connect(), so a RUN_TASK referencing a
        # plugin tag can never race a fresh boot that hasn't loaded it yet.
        self.xparo_engine.sync_bt_plugins()
        # Same reasoning as sync_bt_plugins just above, for Phase 13's
        # inline-authored nodes -- persisted per-node .py files under
        # custom_behaviors/inline_nodes/ from a previous sync.
        self.xparo_engine.sync_bt_inline_nodes()
        # Same reasoning again, for the multi-language custom BT node
        # system's own Python nodes -- persisted per-file .py files under
        # custom_behaviors/custom_node_files/ from a previous sync.
        self.xparo_engine.sync_custom_node_files()
        # Before connect(), so the first connection asks for the ad schedule.
        self.xparo_engine.setup_ads(self.xparo_ads_display, node=self)
        # Before connect(), so the first connection checks the robot model.
        self.xparo_engine.setup_urdf_sync(self.xparo_urdf, self.xparo_urdf_args, node=self,
                                          topic=self.xparo_robot_description_topic)
        # After the robot model (the World link comes with its answers).
        self.xparo_engine.setup_sim_link(self.xparo_sim, self.xparo_open_browser, self.xparo_task, node=self,
                                         topic=self.xparo_robot_description_topic,
                                         offline=self.xparo_make_it_offline)
        self.xparo_engine.connect()
        self.create_timer(SELF_DIAGNOSTICS_PERIOD_SEC, self._publish_self_diagnostics)
        self.create_timer(HEALTH_FLUSH_SEC, self.xparo_engine.flush_health)

    def _publish_self_diagnostics(self):
        """xparo's own health on the standard /diagnostics topic (1 Hz, the
        usual diagnostic_updater rate): dashboard connection, rosbag
        recorder, task engine, disk. rqt_robot_monitor and friends see it,
        and this node's own DiagnosticsAggregator picks it up like any
        other publisher's."""
        try:
            statuses = self.xparo_engine.self_health_statuses()
        except Exception as e:
            self.get_logger().warning(f"couldn't build xparo's own diagnostics: {e}")
            return
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        hardware_id = self.xparo_engine.local_database.unique_id
        for name, level, message in statuses:
            status = DiagnosticStatus()
            status.level = _DIAG_LEVELS.get(level, DiagnosticStatus.ERROR)
            status.name = name
            status.message = message
            status.hardware_id = hardware_id
            msg.status.append(status)
        self.self_diagnostics_pub.publish(msg)

    def _request_restart(self):
        """Called from the OTA update thread once the new version is built:
        stops spinning; main() then shuts down cleanly and re-executes this
        same process with the new code."""
        self.get_logger().info("Restarting xparo to load the updated version...")
        self.restart_requested = True
        rclpy.try_shutdown()

    def _on_task_event(self, kind, info):
        """Engine.on_task_event: a task's start and result, in this node's
        log and (results) on /xparo/task_result -- so a task triggered with
        `ros2 topic pub /xparo/run_task ...` visibly does something here."""
        title = info.get("task_title") or info.get("task_id") or "task"
        run = f"run {info.get('run_id')}" if info.get("run_id") else "not started"
        if kind == "started":
            limit = f", time limit {info['timeout_s']:.0f}s" if info.get("timeout_s") else ""
            self.get_logger().info(f"Task '{title}' started ({run}, trigger {info.get('trigger') or '-'}{limit})")
            return
        if info.get("success"):
            self.get_logger().info(f"Task '{title}' finished: SUCCESS in {float(info.get('duration_s') or 0):.1f}s ({run})")
        elif info.get("outcome") in ("invalid_request", "unknown_task"):
            # Every /xparo/run_task rejection (unparseable, wrong types, too
            # big, inputs it can't fill, a task id it doesn't know) the same
            # way on /rosout: parse errors were ERROR there, the rest only
            # printed (ROSAPI-13) or a WARN "FAILED" (ROSAPI-18).
            self.get_logger().error(f"/xparo/run_task rejected: {info.get('error') or 'invalid request'}")
        elif info.get("outcome") == "busy":
            # A double tap: the run already going on is fine, nothing failed.
            self.get_logger().info(f"Task '{title}' not started: it is already running on this robot (busy)")
        else:
            why = info.get("explanation") or info.get("error") or info.get("outcome") or "failed"
            if info.get("error") and info["error"] not in why:
                why = f"{why} {info['error']}"  # e.g. which node is invalid, not just "it has errors"
            self.get_logger().warning(f"Task '{title}' FAILED ({info.get('outcome') or 'failed'}, {run}): {why}")
        out = String()
        out.data = json.dumps(info, default=str)
        self.task_result_pub.publish(out)




    def navigation_callback(self, msg):
        try:
            for event in msg.event_log:
                ts = event.timestamp.sec + event.timestamp.nanosec * 1e-9
                dt = datetime.fromtimestamp(ts).strftime('%Y-%m-%d %H:%M:%S')
                data = {
                    "node_name": event.node_name,
                    "node_type": event.node_name,
                    "uid": getattr(event, "uid", 0),  # Humble's message has none
                    "prev": str(event.previous_status),
                    "curr": str(event.current_status),
                    "timestamp": ts,
                    "datetime": dt
                }
                self.xparo_engine.add_live_update(data)

        except Exception as e:
            self.get_logger().error(f"Error processing message: {e}")

    def _load_tethered_channels_config(self, path):
        """Returns a list of {"name","host","port"} dicts (transports
        .tethered_tcp.TetheredTcpTransport's channels_config shape), or
        None (that class's own DEFAULT_CHANNELS_CONFIG -- loopback test
        values, not a real link) if path is empty or unreadable. Never
        raises -- a bad path here shouldn't take the whole node down,
        just fall back the same as not setting it at all.
        """
        if not path:
            return None
        try:
            with open(path, 'r') as f:
                data = yaml.safe_load(f) or {}
            channels = data.get("channels", [])
            return [{"name": c["name"], "host": c["host"], "port": int(c["port"])} for c in channels] or None
        except Exception as e:
            self.get_logger().error(f"Failed to load tethered_channels_config_path={path!r}: {e}")
            return None

    def _publish_joy(self, axes, buttons):
        """Passed into Engine as joy_publish -- remote_ops.handle_teleop
        calls this with already-padded axes/buttons (see MIN_JOY_AXES/
        MIN_JOY_BUTTONS in remote_ops.py)."""
        msg = Joy()
        msg.axes = axes
        msg.buttons = buttons
        self.joy_pub.publish(msg)

    ## the data can be used a voice speak
    def call_message(self,message,**kwargs):
        # A dashboard message that arrives while the node is stopping
        # (SIGTERM/Ctrl+C shut the context down before the websocket is
        # closed) has nowhere to go -- skip it rather than print "Failed to
        # publish: publisher's context is invalid", which read as a crash.
        if not self.context.ok():
            return
        try:
            vv = String()
            vv.data = json.dumps(message)
            self.dash_send.publish(vv)
        except Exception as e:
            print(e)

    def live_updates(self,msg):
        try:
            self.xparo_engine.add_live_update(json.loads(msg.data))
        except Exception as e:
            self.get_logger().error(f'Failed to process live history: {str(e)}')

    def task_updates(self,msg):
        try:
            self.xparo_engine.add_task_history(json.loads(msg.data))
        except Exception as e:
            self.get_logger().error(f'Failed to process task history: {str(e)}')

    def ask_question_fun(self, msg):
        try:
            self.xparo_engine.send(str(msg.data).upper())
        except Exception as e:
            self.get_logger().error(f'Failed to send /xparo/ask question: {e}')

    def ask_task_cb(self, msg):
        self.xparo_engine.ask_task_call(msg.data)

    def task_call_confirm_cb(self, msg):
        action = str(msg.data).strip().lower()
        offer = self.xparo_engine.task_call
        handled = offer.confirm() if action == "call" else offer.cancel() if action == "cancel" else None
        if handled is None:
            self.get_logger().error('/xparo/task_call_confirm expects "call" or "cancel"')
        elif not handled:
            self.get_logger().warning("No AI task call is waiting for an answer")

    def _publish_task_call(self, info):
        out = String()
        out.data = json.dumps(info)
        self.task_call_pub.publish(out)
        self.get_logger().info(f"AI task call '{info.get('title') or info.get('task_id')}': {info.get('status')}")

    def run_task_topic_cb(self, msg):
        # Anything on the ROS domain can publish here, so a bad message
        # must never end the node: one malformed override_params used to
        # raise out of this callback, and rclpy.spin takes the whole
        # process down with it (ROSAPI-6). Every rejection also answers
        # invalid_request on /xparo/task_result, so a caller isn't left
        # waiting with only a robot-log line to show for it (ROSAPI-8).
        try:
            payload, problem = task_sync.parse_run_task_message(msg.data)
            if problem:
                # Logged by _on_task_event, like every other rejection.
                task_id = (payload or {}).get("task_id")
                self.xparo_engine.reject_task_request(task_id if isinstance(task_id, str) else None, problem)
                return
            target = payload.get("robot") or payload.get("device_id")
            if not self.xparo_engine.is_this_robot(target):
                self.get_logger().info(f'/xparo/run_task for robot {target!r} ignored: that is not this robot')
                return
            self.xparo_engine.run_task_from_topic(payload.get("task_id"), payload.get("override_params"),
                                                  allow_parallel=bool(payload.get("allow_parallel")))
        except Exception as e:
            self.get_logger().error(f'/xparo/run_task failed: {e!r}')
            self.xparo_engine.reject_task_request(None, f"{type(e).__name__}: {e}")
    ####################################################
    ####################################################

        





def main(args=None):
    rclpy.init(args=args)
    xparo = Xparo()
    try:
        rclpy.spin(xparo)
    except (KeyboardInterrupt, ExternalShutdownException):
        # SIGINT (Ctrl+C, ros2 launch's first stop signal) or SIGTERM /
        # another shutdown -- either way, finish below and exit.
        pass
    except Exception:
        # SIGTERM can shut the context down under a running spin, which
        # then raises RCLError ("the given context is not valid") instead
        # of ExternalShutdownException -- seen on every `robot.sh stop` in
        # the 2026-10-31 field test: a traceback and none of the clean
        # shutdown below. A context that is already gone is a shutdown,
        # not a crash.
        if rclpy.ok():
            raise
    # Sends this session's final Logs_history update (total runtime,
    # average CPU/RAM/disk/GPU consumption across the whole session) while
    # the transport can still actually send it -- only reachable from a
    # graceful stop (Ctrl+C / `ros2 launch` shutting the process down),
    # never a genuine force-kill/crash, the same honest limitation
    # blackbox_manager.py's own rosbag force-exit handling already has.
    try:
        xparo.xparo_engine.local_database.stop_logging_session(xparo.xparo_engine.private_send)
    except Exception as e:
        xparo.get_logger().error(f"Failed to send final logging session update: {e}")
    if xparo.xparo_engine.ad_manager is not None:
        xparo.xparo_engine.ad_manager.stop()
    try:
        # A clean websocket close, so the dashboard shows the robot
        # offline right away instead of after the heartbeat timeout.
        xparo.xparo_engine.transport.close()
    except Exception as e:
        xparo.get_logger().warning(f"Couldn't close the dashboard connection cleanly: {e}")
    try:
        xparo.destroy_node()
    except Exception:
        pass  # context may already be shut down (restart path)
    rclpy.try_shutdown()
    if xparo.restart_requested:
        # Same interpreter, same command line (orig_argv keeps a `-m
        # xparo.xparo_ros` if that's how it was started) and same PID, so
        # ros2 launch / systemd / the terminal keep owning it. Python and
        # everything it loaded is replaced by the freshly built version.
        sys.stdout.flush()
        sys.stderr.flush()
        os.execv(sys.executable, restart_command())


def restart_command():
    """The command line main() re-executes for an in-place restart (OTA). sys.orig_argv is Python 3.10+;
    ROS 2 Foxy (Ubuntu 20.04) runs 3.8, where the restart raised AttributeError instead (XA1 matrix)."""
    orig_argv = getattr(sys, 'orig_argv', None)
    if orig_argv:
        return [sys.executable] + list(orig_argv[1:])
    main_spec = getattr(sys.modules.get('__main__'), '__spec__', None)
    if main_spec is not None and main_spec.name not in (None, '__main__'):
        return [sys.executable, '-m', main_spec.name] + sys.argv[1:]  # started with `python3 -m xparo.xparo_ros`
    return [sys.executable] + sys.argv


if __name__ == '__main__':
    main()
