#!/usr/bin/env python3
"""A goal for Nav2, counted from the place where the robot stands now:

    ros2 run xparo go_ahead 2        two metres ahead
    ros2 run xparo go_ahead 8 3      eight metres ahead and three to the left (-3: to the right)

It looks up the robot's place once and gives Nav2 that goal in the map. Nav2's own command with `frame_id: base_link`
does the same on Jazzy only: Nav2 of Humble counts such a goal from the robot again and again, so the robot drives on
until somebody stops it. Ctrl+C takes the goal back.
"""
import argparse
import math
import sys
import time

WAIT_S = 10.0     # for SLAM's transform and for Nav2
ANSWER_S = 5.0    # Nav2 of Humble sometimes loses its answer to the first goal: then the goal is sent again
ENDS = {4: 'arrived', 5: 'the goal was taken back', 6: 'Nav2 gave up'}    # action_msgs/GoalStatus


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def place_ahead(x, y, yaw, ahead, left=0.0):
    """The place in the map that lies `ahead` and `left` metres from a robot that stands at x, y and looks along yaw."""
    return x + ahead * math.cos(yaw) - left * math.sin(yaw), y + ahead * math.sin(yaw) + left * math.cos(yaw)


def read_args(argv):
    p = argparse.ArgumentParser(prog='go_ahead', description='Gives Nav2 a goal, counted from the robot.')
    p.add_argument('ahead', type=float, help='metres ahead of the robot (negative: behind it)')
    p.add_argument('left', type=float, nargs='?', default=0.0, help='metres to its left (negative: to its right)')
    p.add_argument('--map', default='map', help='the frame the goal is given in (map)')
    p.add_argument('--robot', default='base_link', help="the robot's own frame (base_link)")
    args = p.parse_args(argv)
    if not (math.isfinite(args.ahead) and math.isfinite(args.left)):
        p.error('the metres must be numbers')
    return args


def drive(node, args, say=print):
    """Sends the goal and waits for its end. Returns the exit code: 0 only when Nav2 says that the robot arrived."""
    import rclpy
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener

    buffer = Buffer()
    listener = TransformListener(buffer, node)    # noqa: F841 (it lives as long as this function)
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')

    def wait(ready, seconds):
        end = time.monotonic() + seconds
        while not ready() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        return ready()

    def pose():
        try:
            t = buffer.lookup_transform(args.map, args.robot, Time()).transform    # the newest there is
        except TransformException:
            return None
        return t.translation.x, t.translation.y, yaw_of(t.rotation)

    if not wait(pose, WAIT_S):
        say(f'No transform {args.map} -> {args.robot} yet. SLAM must run, and in XPARO World the page must be open and '
            'connected (press Y there and open Topics).')
        return 1
    if not wait(client.server_is_ready, WAIT_S):
        say('Nav2 is not ready. Wait until its terminal says "Managed nodes are active".')
        return 1

    x, y, yaw = pose()
    gx, gy = place_ahead(x, y, yaw, args.ahead, args.left)
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = args.map
    goal.pose.pose.position.x, goal.pose.pose.position.y = gx, gy
    goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    say(f'The robot is at x {x:.2f}, y {y:.2f} of {args.map}. Goal: x {gx:.2f}, y {gy:.2f}.')

    began, told, handle = time.monotonic(), [time.monotonic()], None

    def feedback(msg):
        if time.monotonic() - told[0] >= 2.0:
            told[0] = time.monotonic()
            say(f'  {msg.feedback.distance_remaining:.1f} m to go')

    try:
        for _ in range(3):
            sent = client.send_goal_async(goal, feedback_callback=feedback)
            if wait(sent.done, ANSWER_S):
                handle = sent.result()
                break
            say('Nav2 did not answer: sending the goal again.')
        if handle is None:
            say('Nav2 does not answer. Look at its terminal.')
            return 1
        if not handle.accepted:
            say('Nav2 refused the goal. Wait until its terminal says "Managed nodes are active", then try again.')
            return 1
        ended = handle.get_result_async()
        while not ended.done():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        if handle is not None:
            back = handle.cancel_goal_async()
            wait(back.done, 3.0)
        say('The goal was taken back.')
        return 130

    status, now = ended.result().status, pose()
    off = f', {math.hypot(now[0] - gx, now[1] - gy):.2f} m from the place' if now else ''
    error = getattr(ended.result().result, 'error_code', 0)
    say(f"{ENDS.get(status, f'ended with status {status}').capitalize()}{off}, after {time.monotonic() - began:.0f} s"
        + (f' (error {error})' if error else '') + '.')
    return 0 if status == 4 else 1


def main(argv=None):
    try:
        import rclpy
        from nav2_msgs.action import NavigateToPose    # noqa: F401
        from rclpy.signals import SignalHandlerOptions
        from rclpy.utilities import remove_ros_args
    except ImportError as e:
        print(f"{e}. Source ROS 2, and install Nav2: sudo apt install ros-$ROS_DISTRO-navigation2")
        return 1
    argv = sys.argv if argv is None else ['go_ahead', *argv]
    args = read_args(remove_ros_args(argv)[1:])
    # Ctrl+C is ours: rclpy's own handler would end the connection before the goal is taken back
    rclpy.init(args=argv, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('go_ahead')
    try:
        return drive(node, args)
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
