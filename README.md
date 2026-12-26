# XPARO

```
    ██╗░░██╗██████╗░░█████╗░██████╗░░█████╗░
    ╚██╗██╔╝██╔══██╗██╔══██╗██╔══██╗██╔══██╗
    ░╚███╔╝░██████╔╝███████║██████╔╝██║░░██║
    ░██╔██╗░██╔═══╝░██╔══██║██╔══██╗██║░░██║
    ██╔╝╚██╗██║░░░░░██║░░██║██║░░██║╚█████╔╝
    ╚═╝░░╚═╝╚═╝░░░░░╚═╝░░╚═╝╚═╝░░╚═╝░╚════╝░
        Live   your   DREAMS   parrallely
```

The ROS 2 package that connects a robot to [XPARO](https://xparo.in): it
keeps the robot online on your project's dashboard, runs the behaviour trees
and tasks you build there, and gives the dashboard remote tools (terminal,
teleop, files, Wi-Fi, ROS bag recording, health).

**Full documentation: <https://xparo.in/docs/>**

Tested on **Ubuntu 24.04 with ROS 2 Jazzy**, and on Foxy, Humble, Kilted,
Lyrical, Rolling and machines without ROS 2: see
[Other ROS 2 versions](#other-ros-2-versions) and [Without ROS 2](#without-ros-2).

## Quick start

1. Sign in at <https://xparo.in/dashboard> and press **New project**.
2. Open the project. In the **Secret Key Manager** on its **Dashboard** page,
   copy the **Project Key** (your project ID), then **Generate** a secret key
   and copy it (it is shown only once).
3. On the robot:

```bash
sudo apt install -y git python3-websocket python3-psutil python3-yaml python3-requests ros-jazzy-py-trees

mkdir -p ~/xparo_ws/src && cd ~/xparo_ws/src
git clone https://github.com/lazyxcientist/xparo_ros2.git
cd ~/xparo_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select xparo

source install/setup.bash
ros2 launch xparo xparo_launch.py \
  xparo_project_id:=<your-project-id> \
  xparo_secret_key:=<your-secret-key> \
  xparo_stage:=development
```

The robot appears on the dashboard's **Robots Fleet** page as online. On its
first connection it receives its own credential and saves it, so later starts
don't depend on the secret key.

`xparo_secret_key:=` on the command line shows the key in `ps` and in your shell
history. To keep it out of both, put it in the environment instead and leave the
`xparo_secret_key:=` line out of `ros2 launch`:

```bash
read -rsp 'Secret key: ' XPARO_SECRET_KEY; echo; export XPARO_SECRET_KEY
```

`xparo_stage:=development` lets the robot run tasks still in development
(every new task starts there). Leave it out on robots that should only run
production tasks.

### Your robot model

xparo sends your robot's model to your project: the URDF that
`robot_state_publisher` publishes on `/robot_description`, with the meshes it
names. Nothing to add to the launch command: start `robot_state_publisher` the
way you already do (your robot's bringup, or a tutorial's launch file) and xparo
picks the model up.

- It is sent when it is new or changed. A new `/robot_description` (a restart
  with another model, or its `robot_description` parameter set) is sent within
  seconds; a restart with the same model only checks it (nothing is uploaded).
- Start xparo where the robot's description packages are installed (source that
  workspace first): the meshes are read from this machine. Only mesh files
  (.stl .obj .dae .glb .gltf .bin) are ever read besides the URDF itself.
- A robot in a namespace publishes `/<namespace>/robot_description`: add
  `xparo_robot_description_topic:=/<namespace>/robot_description`.
- `xparo_urdf:=off` turns it off. A project that does not take robot models
  answers with a 404: xparo says so in one line at start and sends nothing.
- A mesh the website refuses is left out (the log names its path) and the rest
  is still sent; it is sent again once you change that file. A model the
  website refuses as a whole is offered again when the URDF or a mesh changes,
  not on every start.

### Test in XPARO World

When your project has XPARO World, the World can be your robot's simulator: it
loads the model above, simulates its sensors, drives its wheels from `/cmd_vel`
and talks to your ROS 2 graph through rosbridge. Nav2's TurtleBot 4 simulation
on Jazzy, with XPARO World in place of Gazebo, in three terminals:

```bash
sudo apt install -y ros-jazzy-rosbridge-suite ros-jazzy-navigation2 ros-jazzy-nav2-bringup

# once: Nav2's params with a rolling global costmap, 50 m around the robot (why: "Run a World task through Nav2")
sed -e 's/plugins: \["static_layer", "obstacle_layer", "inflation_layer"\]/rolling_window: true\n      width: 50\n      height: 50\n      plugins: ["obstacle_layer", "inflation_layer"]/' \
  $(ros2 pkg prefix --share nav2_bringup)/params/nav2_params.yaml > ~/nav2_world.yaml
test "$(grep -c 'rolling_window: true' ~/nav2_world.yaml)" = 2 || echo 'ERROR: ~/nav2_world.yaml has no rolling global costmap: the sed changed nothing (is nav2_bringup installed? has its global_costmap plugins line changed?)' >&2

# 1. rosbridge, which the World page connects to
ros2 launch rosbridge_server rosbridge_websocket_launch.xml address:=127.0.0.1

# 2. the TurtleBot 4 with Nav2, SLAM and RViz, on sim time, without Gazebo
ros2 launch nav2_bringup tb4_simulation_launch.py use_simulator:=False slam:=True params_file:=$HOME/nav2_world.yaml

# 3. xparo in sim mode
ros2 launch xparo xparo_launch.py xparo_project_id:=<your-project-id> xparo_stage:=development use_sim_time:=true
```

xparo sends the TurtleBot's model, then prints the project's XPARO World link
and opens it in your browser, once per launch. Press **Start** there; in the
World's ROS 2 panel set **map → odom** and **URDF joint frames** to Off (SLAM
and robot_state_publisher publish them) and connect. The World then publishes
`/clock`, `/scan`, `/odom` and `/tf`, and Nav2 drives the robot through
`/cmd_vel`. Until it connects, the nodes on sim time wait.

- `use_sim_time:=true` puts xparo in sim mode; the xparo node itself stays on
  wall time. Without it, xparo still notices a `robot_state_publisher` running
  on sim time.
- `xparo_task:="<task title or id>"` (optional) opens the World with that task
  selected in its Tasks view; the title is matched with case ignored. For
  example `xparo_task:="Patrol A"`.
- The link opens Private, your project's own room: nobody outside the project
  sees the robot. **Go Live** on the page's start card, or World > Room, takes
  it to Live, the shared open world.
- `make_it_offline:=true` (default `false`) adds `&offline=1` to the link. The
  page is then never in Live, and on its first load it downloads the map around
  the robot's spawn (1 km) into the browser. Later loads use the kept map, and
  you can manage the kept areas in World > Room > Offline areas. The
  heartbeat tells the website too, so while such a robot is there the project's
  **Enter sim world** opens Private, and once in each browser it downloads the
  map too.
- The link is only printed, not opened, over SSH, as root, in Docker or WSL,
  without a desktop, or with `xparo_open_browser:=false`. Open it on the
  machine that runs rosbridge: the page connects to `localhost:9090`.
- With `use_simulator:=False` the launch file still starts Gazebo's ROS bridge.
  Without Gazebo it sends nothing, and the World ignores it and supplies
  `/clock` itself. A simulator that really runs (Gazebo publishing `/clock`)
  can't share the robot with the World: xparo says so and opens nothing, and
  the World's ROS 2 bridge refuses to connect.
- The TurtleBot 3: `tb3_simulation_launch.py` with the same arguments
  (`use_simulator:=False slam:=True params_file:=$HOME/nav2_world.yaml`). It
  also starts its Gazebo spawner, which waits for a Gazebo that never comes and
  logs `Requesting list of world names.` every 5 s until you stop the launch;
  that is harmless.

#### Run a World task through Nav2

While the World's ROS 2 bridge is connected and Nav2 runs (the launch
above), a World task's `NavigateTo` and `DockRobot` go to Nav2: the World
sends a `nav2_msgs/action/NavigateToPose` goal to `/navigate_to_pose`
through rosbridge, follows its feedback and ends on Nav2's result
(succeeded, aborted or canceled). Nav2 alone drives `/cmd_vel` then; the
World's own driver stays off. With no Nav2 in the graph, or no bridge, the
same task runs on the World's built-in driver. The Tasks view says which
before you press Run, on the running task and on its result
("NavigateTo and DockRobot: **Nav2**" or "**built-in driver**"), and the
task report records it (`driver`; per action Nav2's status, its recoveries,
the goal in the `map` frame and the robot's true distance from the place).

Why `~/nav2_world.yaml` (the tutorial's first step): in the open, Nav2's
default global costmap is SLAM's map, which ends where the lidar stops
seeing (at the Balzers start spot it ended at the robot), and Nav2 refuses a
goal outside it: `START_OUTSIDE_MAP` (error 203) or `GOAL_OUTSIDE_MAP` (204).
That file gives Nav2 a rolling global costmap instead (SLAM still gives
`map` → `odom`). It is centred on the robot, so a 50 m window reaches 25 m
from it: set `width` and `height` (metres) to at least twice the distance of
the farthest place one goal goes to, plus a few metres. A place farther than
that fails with error 204 and the World says to raise them. A bigger window
costs Nav2 more memory and planning time (at 0.05 m cells, 50 m is a
1000 × 1000 grid).

A new project's first robot model brings the example task *Example:
patrol A, B and back* and its places. Terminal 3, xparo, opens the World
with it picked:

```bash
ros2 launch xparo xparo_launch.py xparo_project_id:=<your-project-id> xparo_stage:=development \
  use_sim_time:=true xparo_task:="Example: patrol A, B and back"
```

Press **Start**, let the bridge connect, open the Tasks view and wait until
it says "NavigateTo and DockRobot: **Nav2**" (the bridge's panel, World (Y)
› Topics, says **Nav2 runs here**; Nav2's lifecycle activates `bt_navigator`
once SLAM's `map` → `odom` is there), then **Run in the world**. The World
looks for Nav2 every 5 s, but only while the Tasks view or the bridge's panel
is open or a task runs.

- Places are stored in World coordinates; the goal goes to Nav2 in the
  `map` frame. The World compares the robot's true pose with the pose
  `/tf` gives it in `map` (`map` → `odom` from SLAM or AMCL, `odom` → base
  from the World) and moves the place by that difference, read once per
  goal. With the World's own `map` → `odom` (the panel's option On) the two
  frames are the same.
- The action fails with the reason, and no goal goes out, when `/tf` has no
  `map` → `odom` within 4 s (SLAM or AMCL has no map or pose yet) or it is
  more than 2 s old (it stopped updating), or when Nav2 rejects the goal.
- When Nav2 says it arrived but the robot is farther from the place than the
  action's `tolerance` (default 0.5 m; `DockRobot` 0.5 m), the World measures
  through `map` → `odom` of that moment. If SLAM's map has drifted from the
  World by enough to explain it (an open street gives SLAM little to match:
  0.55-2.65 m per leg of the example patrol in our runs), it sends the place
  again where that map has it now, at most 3 goals, then fails and says how
  far off the robot is. The run's report has `resent` (goals sent again) and
  `drift_m` (how far from the place the robot was at the first "arrived").
  If not, Nav2 stopped within its own goal tolerance, which is looser than
  the task's: the action fails (with SLAM's map after one goal again, since
  SLAM may still correct `map` → `odom` just after Nav2's last check) and
  says so. Tighten `xy_goal_tolerance` (FollowPath's `general_goal_checker`;
  0.25 m in Nav2's default params) or raise the task's `tolerance`.
- One goal at a time: when a task stops one goal and starts the next in the
  same tick (a reactive tree's "battery low: halt `NavigateTo`, start
  `DockRobot`"), the next goal goes once Nav2 has ended the first.
- If Nav2 stops while a goal is out (its launch ended), the action fails after
  two checks of the graph 5 s apart. A goal whose feedback stops for 10 s
  (Nav2 restarted between two checks), or that got neither feedback nor
  result for 10 s while Nav2 isn't confirmed in the graph (30 s while it is),
  fails too. rosbridge_suite 2.7.1 itself keeps waiting for that goal's result
  in a thread until rosbridge restarts; the World sends nothing more for it.
- When it first finds Nav2, the World checks that this rosbridge passes
  Nav2's action: it sends a goal to `/navigate_to_pose` with a field the goal
  doesn't have (`xparo_sim_action_check`), which rosbridge refuses before it
  makes an action client, so nothing reaches Nav2 and nothing stays in
  rosbridge. Your rosbridge terminal shows that as one line, once per page
  and rosbridge URL: `[ERROR] ... send_action_goal to '/navigate_to_pose'
  failed: Message type nav2_msgs/NavigateToPose_Goal does not have a field
  xparo_sim_action_check`. A rosbridge that sends nothing back in 5 s (no
  action support, or an `actions_glob` that leaves out `/navigate_to_pose`)
  is asked again at the next checks (3 times a connection); until it answers
  it never gets a goal, the World uses the built-in driver and the panel says
  why.
- Keep rosbridge's `send_action_goals_in_new_thread` at its default, true:
  with false, a World goal holds rosbridge's incoming queue for the whole
  goal, so no `/clock` or `/tf` from the World gets in and a cancel waits.
- **Cancel** in the Tasks view, the World's emergency stop (the **Stop**
  button or K), Disconnect and closing the tab cancel the goal. Disconnect
  waits up to 2 s for Nav2 to confirm.
  A goal left behind when the connection dropped, or by a Disconnect Nav2
  didn't confirm, is cancelled at the next connect to the same rosbridge URL from
  the same project within 15 minutes; that cancels every goal
  `/navigate_to_pose` has, one sent from RViz too.
- After the emergency stop, `/cmd_vel` from ROS (Nav2's too) and every task
  are refused until you press **Release** on the page (or **Resume ROS
  commands** in the bridge's panel). ROS 2 sees it as `/xparo/estop`
  (`std_msgs/msg/Bool`, true while stopped, 5 Hz).
- `/xparo/real_time_factor` (`std_msgs/msg/Float32`, about 1 Hz) is the
  simulated seconds per real second. Under 1.0 the World runs slower than
  real time on that computer: Nav2 and SLAM follow `/clock`, but a node on
  wall time (`use_sim_time` false) sees a slow robot.
- `/odom` and `/tf` go out at their own times. A node that looks a transform up
  at the time of an `/odom` message gives the lookup a timeout of 50 ms, or it
  can fail with "extrapolation into the future".
- While a ROS node drives `/cmd_vel` through the bridge (a teleop), a World
  task doesn't start; a task on the built-in driver stops when one starts.
  One driver at a time.

#### Without Nav2's simulation launch

For your own robot, or to start the pieces yourself: `robot_state_publisher`
and Nav2 on sim time, with rosbridge and xparo as above (terminals 1 and 3)
and `~/nav2_world.yaml` from the tutorial's first step. The sed and its check
fit only Nav2's stock params file. For your own params file, make the same
change by hand in a copy: under `global_costmap:` › `global_costmap:` ›
`ros__parameters:` set `rolling_window: true`, `width: 50` and `height: 50`
(metres, see above), and remove `"static_layer"` from its `plugins` list;
then pass that copy as `params_file:=`.
For the TurtleBot 4:

```bash
# robot_state_publisher with the TurtleBot 4's model, on sim time
ros2 run robot_state_publisher robot_state_publisher --ros-args -p use_sim_time:=true \
  -p robot_description:="$(xacro $(ros2 pkg prefix --share nav2_minimal_tb4_description)/urdf/standard/turtlebot4.urdf.xacro)"

# Nav2 with SLAM, on sim time (RViz: ros2 launch nav2_bringup rviz_launch.py use_sim_time:=True)
ros2 launch nav2_bringup bringup_launch.py slam:=True use_sim_time:=True params_file:=$HOME/nav2_world.yaml
```

#### Arms and joints (ros2_control)

The World can also be your robot's ros2_control hardware: your own
`controller_manager` and controllers (joint_trajectory_controller,
forward_command_controller, diff_drive_controller, MoveIt) run as on the
robot, with the hardware plugin `topic_based_ros2_control/TopicBasedSystem`.
It sends the commands as `sensor_msgs/msg/JointState` on
`/robot_joint_commands`; the World moves those joints (position or velocity
commands) and publishes their states on `/robot_joint_states`. In the URDF you
load for the simulation (a robot without a `<ros2_control>` block gets neither
topic):

```xml
<ros2_control name="MyRobotSystem" type="system">
  <hardware>
    <plugin>topic_based_ros2_control/TopicBasedSystem</plugin>
    <param name="joint_commands_topic">/robot_joint_commands</param>
    <param name="joint_states_topic">/robot_joint_states</param>
    <param name="trigger_joint_command_threshold">-1</param>
  </hardware>
  <joint name="shoulder_joint">
    <command_interface name="position"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
  <joint name="left_wheel_joint">
    <command_interface name="velocity"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
  <!-- right_wheel_joint as left_wheel_joint -->
</ros2_control>
```

Keep `trigger_joint_command_threshold` at -1: with the plugin's default it
stops sending once the position joints are where they should be, and the
wheels' velocity commands with them. Declare one command interface per joint:
a joint with both `position` and `velocity` follows the position (the plugin
sends a value for every declared interface, 0.0 for the one no controller
uses). A comment in the URDF with a colon and a space (`<!-- note: ... -->`)
stops `robot_state_publisher` below from reading `-p robot_description:=`:
take it out or reword it.

ros2_control and its controllers:

```bash
sudo apt install -y ros-jazzy-ros2-control ros-jazzy-ros2-controllers
```

topic_based_ros2_control may have no apt package for your ROS 2
(`apt-cache policy ros-jazzy-topic-based-ros2-control` prints nothing then);
build it in your workspace (`sudo rosdep init` once per computer and
`rosdep update` first, if you have never used rosdep):

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/PickNikRobotics/topic_based_ros2_control.git
cd ~/ros2_ws && rosdep install --from-paths src --ignore-src -y
colcon build --packages-select topic_based_ros2_control --cmake-args -DBUILD_TESTING=OFF && source install/setup.bash
```

`-DBUILD_TESTING=OFF` skips the package's own tests: without it CMake stops
at `find_package(ros_testing)`, a test-only package that only the
`rosdep install` line installs.

A controllers file for that robot, `my_controllers.yaml`:

```yaml
controller_manager:
  ros__parameters:
    update_rate: 50
    use_sim_time: true
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    arm_controller:
      type: forward_command_controller/ForwardCommandController
    diff_drive_controller:
      type: diff_drive_controller/DiffDriveController

arm_controller:
  ros__parameters:
    joints: [shoulder_joint]
    interface_name: position

diff_drive_controller:
  ros__parameters:
    left_wheel_names: [left_wheel_joint]
    right_wheel_names: [right_wheel_joint]
    wheel_separation: 0.36
    wheel_radius: 0.07
    enable_odom_tf: false
```

Keep `update_rate` at 100 or below in the simulation: each command message
crosses rosbridge and the browser (the World's ROS 2 panel shows their rate
and warns above 200 a second).

Then, with rosbridge and xparo as above (terminals 1 and 3) and the World
connected (it publishes `/clock`; on sim time the controllers wait for it),
on sim time, each long-running command in its own terminal:

```bash
# 4. robot_state_publisher with your model
ros2 run robot_state_publisher robot_state_publisher --ros-args -p use_sim_time:=true \
  -p robot_description:="$(xacro my_robot.urdf.xacro)"

# 5. controller_manager with the World as its hardware (this terminal needs the
#    workspace that has topic_based_ros2_control, or it can't load the plugin)
source ~/ros2_ws/install/setup.bash
ros2 run controller_manager ros2_control_node --ros-args --params-file my_controllers.yaml

# 6. the controllers, then a check and two commands
ros2 run controller_manager spawner joint_state_broadcaster arm_controller diff_drive_controller
ros2 control list_controllers
ros2 topic pub --once /arm_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.3]}"
ros2 topic pub -r 10 /diff_drive_controller/cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.2}}}"
```

- The World's Joints panel (Robot sheet) shows **commanded by ROS** on each
  joint your controllers drive; **Take back** there ignores that joint's
  commands until **Let ROS drive**. The emergency stop (**Stop** or K) stops
  the base and every joint where they are and holds new ROS commands until
  **Release** on the page (or **Resume ROS commands** in the ROS 2 panel).
  The Joints panel's own sliders still move a joint. After Release your
  controllers' latest command applies at once: an arm jumps to where its
  controller now wants it.
- As soon as `ros2_control_node` runs, the plugin sends every command
  interface's value, 0.0 until a controller writes one (or the joint's state
  interface `initial_value`), so the arm goes to 0 then. A deactivated
  position controller's last command stays and is still sent: the joint holds
  there.
- A drive wheel takes velocity commands only. While they come (each lapses
  500 ms after the last) they win over `/cmd_vel`; a person at the keys wins
  over both.
- `enable_odom_tf: false`: the World publishes `odom` → base itself.
  diff_drive_controller's own odometry is on `/diff_drive_controller/odom`.
- joint_state_broadcaster publishes `/joint_states` for the `<ros2_control>`
  joints. While it does, the World leaves those joints out of its own
  `/joint_states` (the others, a caster or a mimic finger, still go out),
  so the two don't fight in RViz; the ROS 2 panel says so.
- Effort commands are not simulated.
- A wheel's `/joint_states` position and velocity follow its own joint axis,
  mirrored wheels (axis along -y) included.
- A relative `joint_commands_topic` or `joint_states_topic` is taken in the root
  namespace; with a namespaced controller_manager give absolute names.
- Velocity commands lapse 500 ms (wall time) after the last: below about 2
  frames a second (a very heavy world, a background tab) they lapse between
  frames and the joints stop and start.
- The World caps the drive at the DiffDrive plugin's `max_linear_velocity`
  both ways (`min_linear_velocity` is not read).
- Check the World without a controller manager:
  `ros2 topic pub -r 20 /robot_joint_commands sensor_msgs/msg/JointState "{name: [shoulder_joint], position: [0.3]}"`,
  then `ros2 topic echo /robot_joint_states sensor_msgs/msg/JointState --once`
  (with the type it does not depend on the ROS 2 daemon having seen the topic yet).

### Other ROS 2 versions

The commands above are for Jazzy. On another ROS 2, put its name in the three
places that say `jazzy` (`ros-humble-py-trees`, `source /opt/ros/humble/setup.bash`,
`ros-humble-xacro`).

| ROS 2 | Ubuntu | Notes |
|---|---|---|
| Jazzy | 24.04 | Everything works. |
| Lyrical, Rolling | 26.04 | Everything works. |
| Kilted | 24.04 | Everything works except recording ROS bags from the dashboard: Kilted's rosbag2 recorder has no Record service, so `record_bags:=true` starts no recorder and the node says so once at start. |
| Humble | 22.04 | As Kilted (Humble's rosbag2 never had the service). |
| Foxy (end of life) | 20.04 | As Humble, and C++ custom behaviour-tree nodes are not available (they need BehaviorTree.CPP 4, which Foxy doesn't have). |

C++ custom nodes need `ros-<distro>-behaviortree-cpp` and `nlohmann-json3-dev`;
JavaScript custom nodes need Node.js (`node`). Neither is needed for anything else.

### Without ROS 2

The connection, tasks, behaviour trees and remote tools also run on a machine
without ROS 2 (Python 3.8 or newer), from the same repository:

```bash
sudo apt install -y git python3-venv          # Ubuntu / Debian; other systems: git and Python's venv
git clone https://github.com/lazyxcientist/xparo_ros2.git
python3 -m venv ~/xparo-venv && . ~/xparo-venv/bin/activate
pip install ./xparo_ros2
read -rsp 'Secret key: ' XPARO_SECRET_KEY; echo; export XPARO_SECRET_KEY
xparo-robot --project-id <your-project-id> --stage development
```

The secret key is needed only on the first start; the robot then uses its own
saved credential. Ctrl+C stops it.

- What needs ROS 2 itself is not there: ROS topics, `/diagnostics` and `/rosout`
  health, ROS bag recording, ROS parameters and ads. The robot model is sent only
  with `--urdf <a .urdf or .xacro file>` (there is no `/robot_description`
  without ROS 2).
- The example custom nodes (`custom_behaviors/` in the repository) are not part
  of the pip install.
- The robot's credential and its synced data are kept inside the venv. Keep the
  venv, and never install with `sudo pip`. Removing the venv removes the
  credential: the server then refuses the robot until the project Owner presses
  **Reset robot sign-in** (Robots Fleet, the robot, **Power**).

## Learn more

| | |
|---|---|
| [Install and run](https://xparo.in/docs/robot/install.html) | Step by step, with the messages you should see |
| [Configuration](https://xparo.in/docs/robot/configuration.html) | Every launch parameter, with a command builder |
| [ROS 2 topics](https://xparo.in/docs/robot/topics.html) | `/xparo/ask`, `/xparo/ask_task`, `/xparo/run_task`, `/joy`, ... |
| [Behaviour trees](https://xparo.in/docs/robot/behaviour-trees.html) | Nodes, expressions and run results |
| [Custom nodes](https://xparo.in/docs/robot/custom-nodes.html) | Python, C++, JavaScript and Bash nodes |
| [Troubleshooting](https://xparo.in/docs/robot/troubleshooting.html) | When the robot doesn't show up |

For developers of this package: [TESTING.md](TESTING.md) exercises the remote
features against a running robot, and [test/README.md](test/README.md)
describes the `pytest` suite.

Contact: xpassistantpersonal@gmail.com
