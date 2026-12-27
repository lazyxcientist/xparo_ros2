"""XPARO without ROS 2: keep this machine online in an XPARO project.

    pip install git+https://github.com/lazyxcientist/xparo_ros2.git     (Python 3.8+, in a venv)
    read -rsp 'Secret key: ' XPARO_SECRET_KEY; echo; export XPARO_SECRET_KEY
    xparo-robot --project-id <your-project-id> [--stage development]
    (or: python3 -m xparo.standalone ...; XPARO_PROJECT_ID works instead of --project-id)

The secret key is needed only on the first start; the robot then uses its own saved credential. The robot's
data is kept inside the venv (keep the venv; never `sudo pip`), a second copy of the credential in
~/.config/xparo. The environment keeps the key out of `ps` and shell history; --secret-key still works.

This runs the same Engine the ROS 2 node (xparo_ros.py) drives: the connection and this robot's own
credential, the heartbeat, the dashboard's remote tools (terminal, files, health, OTA status), synced tasks
and behaviour trees (built-in nodes and Python / C++ / JavaScript / Bash custom nodes; the repository's
example nodes aren't installed), task history and the robot model (--urdf <file>). What needs ROS 2 itself
is not there: topics (/xparo/*, /joy), /diagnostics and /rosout, rosbag recording, ROS parameters, ads and
--urdf auto. Ctrl+C stops it cleanly.
"""
import argparse
import os
import signal
import sys
import threading

HEALTH_PERIOD_SEC = 2.0


def build_parser():
    p = argparse.ArgumentParser(prog="xparo-robot", description=__doc__.split("\n\n")[0])
    p.add_argument("--project-id", default=os.environ.get("XPARO_PROJECT_ID", ""),
                   help="the project's Project Key (env XPARO_PROJECT_ID)")
    p.add_argument("--secret-key", default=os.environ.get("XPARO_SECRET_KEY", ""),
                   help="a project secret key; after the first connection the robot's own saved credential is "
                        "used (env XPARO_SECRET_KEY)")
    p.add_argument("--stage", default="production",
                   help="which task stages this robot runs: production (default) or development")
    p.add_argument("--urdf", default="", help="a .urdf / .xacro file to send as this robot's model")
    p.add_argument("--urdf-args", default="", help='xacro arguments: "name:=value other:=value"')
    p.add_argument("--connection-type", default="websocket", choices=["websocket", "hybrid", "rest"])
    p.add_argument("--environment", default="production", choices=["production", "local"],
                   help=argparse.SUPPRESS)
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    if not args.project_id:
        build_parser().error("--project-id (or XPARO_PROJECT_ID) is required")
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except AttributeError:
        pass
    from .engine import Engine
    from .bt_engine.executor import BehaviorTreeExecutor

    engine = Engine(args.secret_key, args.project_id, connection_type=args.connection_type,
                    environment=args.environment, xparo_stage=args.stage)
    # No ROS node: built-in and custom (Python / C++ / JavaScript / Bash) behaviour-tree nodes run; nodes that
    # need ROS 2 (ParamSet, Nav2-backed ones) fail their run with a reason, as on a robot without them.
    engine.bt_executor = BehaviorTreeExecutor(None, engine)
    engine.on_task_event = _print_task_event
    engine.sync_bt_plugins()
    engine.sync_bt_inline_nodes()
    engine.sync_custom_node_files()
    engine.setup_urdf_sync(args.urdf, args.urdf_args)
    engine.connect()

    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    try:
        # what the ROS 2 node's 2 s timer does (xparo_ros.py): among others, it resends the task-history records
        # the server hasn't confirmed yet -- without it a no-ROS robot never sent them again
        while not stop.wait(HEALTH_PERIOD_SEC):
            try:
                engine.flush_health()
            except Exception as e:  # noqa: BLE001 -- keep the robot online whatever one round does
                print(f"Couldn't send the health / task history round: {e}")
    except KeyboardInterrupt:
        pass
    try:
        engine.local_database.stop_logging_session(engine.private_send)
    except Exception as e:  # noqa: BLE001 -- best effort on the way out
        print(f"Couldn't send the final logging session update: {e}")
    engine.transport.close()
    return 0


def _print_task_event(kind, info):
    title = info.get("task_title") or info.get("task_id") or "task"
    if kind == "started":
        print(f"Task '{title}' started (run {info.get('run_id')})")
    elif info.get("success"):
        print(f"Task '{title}' finished: SUCCESS in {float(info.get('duration_s') or 0):.1f}s")
    else:
        print(f"Task '{title}' FAILED ({info.get('outcome') or 'failed'}): "
              f"{info.get('explanation') or info.get('error') or ''}")


if __name__ == "__main__":
    sys.exit(main())
