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

It is built in layers. Take the ones you need:

- **The core** is plain Python (3.8 or newer): the connection, tasks, behaviour
  trees and remote tools. It also runs [without ROS 2](#without-ros-2).
- **The ROS 2 node** on top of it adds your robot's graph: topics, parameters,
  health, ROS bags, the robot model and Nav2 goals.
- **Your own nodes** plug into the behaviour trees: code nodes from the
  dashboard (Python, C++, JavaScript, Bash) or plugins already on the robot.
- **XPARO World**, a simulator in a web page, is not part of this package. It
  joins the same ROS 2 graph through rosbridge: [Test in XPARO World](#test-in-xparo-world).

Which ROS 2 versions were tested, and with what result: one table,
[ROS 2 versions](#ros-2-versions).

## Quick start

1. Sign in at <https://xparo.in/dashboard> and press **New project**.
2. Open the project. In the **Secret Key Manager** on its **Dashboard** page,
   copy the **Project Key** (your project ID), then **Generate** a secret key
   and copy it (it is shown only once).
3. On the robot:

```bash
source /opt/ros/jazzy/setup.bash      # your ROS 2 version. It sets $ROS_DISTRO, which the commands below use
sudo apt install -y git python3-websocket python3-psutil python3-yaml python3-requests ros-$ROS_DISTRO-py-trees

mkdir -p ~/xparo_ws/src && cd ~/xparo_ws/src
git clone https://github.com/lazyxcientist/xparo_ros2.git
cd ~/xparo_ws
colcon build --packages-select xparo

source install/setup.bash
ros2 launch xparo xparo_launch.py \
  xparo_project_id:=<your-project-id> \
  xparo_secret_key:=<your-secret-key> \
  xparo_stage:=development
```

The robot appears on the dashboard's **Robots Fleet** page as online. On its
first connection it receives its own credential and saves it, so later starts
don't depend on the secret key. A second copy is in `~/.config/xparo`: the robot
stays signed in when you delete `build`, `install` and `log`.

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

When your project has XPARO World (a private beta), the World can be your
robot's simulator: it loads the model above, simulates its sensors, drives its
wheels from `/cmd_vel` and talks to your ROS 2 graph through rosbridge.

Do the [Quick start](#quick-start) first: this part uses the package you built
there and your project ID. End the xparo that runs there with Ctrl+C. Then one
command starts everything on your side, Nav2 included. Here with Nav2's TurtleBot
4, on Jazzy:

```bash
# in every new terminal: your ROS 2 version, then the package you built
source /opt/ros/jazzy/setup.bash
source ~/xparo_ws/install/setup.bash

# once: rosbridge, Nav2, SLAM, RViz and xacro
sudo apt install -y ros-$ROS_DISTRO-rosbridge-suite ros-$ROS_DISTRO-navigation2 \
  ros-$ROS_DISTRO-slam-toolbox ros-$ROS_DISTRO-rviz2 ros-$ROS_DISTRO-xacro
# once: the TurtleBot 4's model (not on Humble, see below)
sudo apt install -y ros-$ROS_DISTRO-nav2-minimal-tb4-description

ros2 launch xparo world_nav2_launch.py xparo_project_id:=<your-project-id> xparo_stage:=development \
  urdf:=package://nav2_minimal_tb4_description/urdf/standard/turtlebot4.urdf.xacro
```

1. xparo sends the robot's model to your project, prints the project's XPARO
   World link and opens it in your browser, once per launch. Press **Start**
   there.
2. The page connects to rosbridge by itself and publishes `/clock`, `/scan`,
   `/odom` and `/tf`. Until then the nodes wait.
3. When the terminal says `[lifecycle_manager_navigation]: Managed nodes are
   active`, press **Nav2 Goal** in RViz and click on the map: Nav2 drives the
   robot through `/cmd_vel`. World goes on when you switch to RViz
   ([if not](#when-something-does-not-work)). From a second terminal
   `ros2 run xparo go_ahead 2` sends it two metres ahead.

Ctrl+C in that terminal stops all of it.

The robot starts on level ground where there is some near you: beside you, or in
the middle of the street when you stand on a footpath. Two things to know before
you send it farther:

- **A 2D lidar does not see a kerb.** A footpath in World is 2 m wide with a
  15 cm drop on both sides. There your robot needs a cliff sensor, a depth camera
  or a keep-out map, as in reality.
- **Nav2's stock planner (NavFn) does not drive straight.** On empty ground we
  measured 1.4 to 2.3 m beside the line of a 30 m goal, and still 0.9 m instead of
  1.4 m with Nav2's Theta* planner: leave the robot that room.

| | Before | With `world_nav2_launch.py` |
|---|---|---|
| Nav2's TurtleBot 4 | 3 terminals, and a `sed` over Nav2's settings | 1 terminal |
| Your own robot | 5 terminals, about 17 steps | 1 terminal with `urdf:=`; 2 when your own launch files publish the model |

On a system with only ROS 2's base, the `apt` lines download about 590 MB on
Jazzy and about 490 MB on Humble (some 60 MB less when the packages you have are
up to date), and no Gazebo. Nav2's own bringup package is not needed: on Jazzy
it brings Gazebo along (775 MB in all).

**On Humble** Nav2 has no TurtleBot 4 package. Leave the second `apt` line out and
use the TurtleBot 3 that comes with xparo:

```bash
ros2 launch xparo world_nav2_launch.py xparo_project_id:=<your-project-id> xparo_stage:=development \
  urdf:=package://xparo/models/turtlebot3_waffle/turtlebot3_waffle.urdf
```

It is Nav2's own model, so it works on Jazzy too. The TurtleBot 4 is the better
choice where you can have it: its lidar sees 20 m in this robot file (12 m on the
real sensor), the TurtleBot 3's 3.5 m.

**On open ground SLAM drifts, with both robots.** Where the lidar hits nothing,
SLAM can only follow the odometry, and Nav2 says "arrived" beside the place: 30 m
over an open car park the TurtleBot 4 ended 0.6 to 2.0 m off, on an open street
the TurtleBot 3 after 12 m 0.7 to 2.3 m. Add `slam:=false` there: World then sends
the robot's true position.

Measured on Humble with this command and the TurtleBot 3: the link after 9 s, the
page connected after 17 s, Nav2 active after 19 s. World's example patrol through
Nav2 ended 0.25 to 0.28 m from its three places.

#### What it starts, and how to switch it off

Every part can be switched off, so you can keep your own launch files and take
only what they lack:

| Part | Switch it off | Or change it |
|---|---|---|
| rosbridge on `127.0.0.1:9090`, where the World page looks for it | `rosbridge:=false` | `rosbridge_port:=`, `rosbridge_address:=` |
| xparo in sim mode: sends the model, opens the World page | `xparo:=false` | all arguments of `xparo_launch.py` work here too |
| `robot_state_publisher` | leave `urdf:=` out | `urdf:=` a path or `package://<package>/<path>`, `.urdf` or `.xacro` |
| SLAM (slam_toolbox) | `slam:=false` | `slam_params_file:=` |
| Nav2 | `nav2:=false` | `params_file:=` |
| RViz; the view follows the robot | `rviz:=false` | `rviz_config:=` |

- `slam:=false map:=$HOME/my_map.yaml`: your own map with AMCL instead of SLAM,
  for example one you saved with
  `ros2 run nav2_map_server map_saver_cli -f ~/my_map`. Tell AMCL where the robot
  stands with RViz's **2D Pose Estimate**.
- `slam:=false` alone: World itself sends `map` → `odom`, the robot's true
  position. Nav2 then runs without any localisation error.
- `ros2 launch xparo world_nav2_launch.py --show-args` lists every argument.

#### Your own robot

```bash
ros2 launch xparo world_nav2_launch.py xparo_project_id:=<your-project-id> xparo_stage:=development \
  urdf:=$HOME/my_robot/urdf/my_robot.urdf.xacro
```

- Do your own launch files start `robot_state_publisher`? Start them in a second
  terminal, on sim time (`use_sim_time:=true`), and leave `urdf:=` out.
- The settings are made for a robot of about a TurtleBot's size and speed, with a
  link named `base_link` and a lidar on `/scan`. For another robot change a copy:

  ```bash
  cp $(ros2 pkg prefix --share xparo)/config/world_nav2/nav2_$ROS_DISTRO.yaml ~/my_nav2.yaml
  ```

  Change `robot_radius` in it (twice: local and global costmap) and the speeds,
  then add `params_file:=$HOME/my_nav2.yaml` to the command. (On a release later
  than Jazzy copy `nav2_jazzy.yaml`.)
- They drive 0.3 m/s at most, as the real TurtleBot 4 does in its normal mode.
  Faster, World's wheels slip more and the odometry is further off, which SLAM pays
  for. Where to raise it stands in the file.
- These settings are Nav2's stock ones with a few changes, each marked `WORLD:`
  in the file. The one that matters: in the open, Nav2's global costmap is
  SLAM's map, which ends where the lidar has seen something so far, and Nav2
  refuses a goal outside it (`START_OUTSIDE_MAP`, error 203, or
  `GOAL_OUTSIDE_MAP`, 204). Here the global costmap is a window of 100 × 100 m
  that moves with the robot (`rolling_window: true`), so a goal can be up to 50 m
  away. For farther goals set `width` and `height` to at least twice the
  distance; a bigger window costs Nav2 memory and planning time. Make the same
  change when you use a settings file of your own.
- SLAM runs with slam_toolbox's own settings and two changes, which a
  `slam_params_file:=` of your own needs too: `base_frame: base_link`, and
  `use_response_expansion: false`. When a scan matches nothing, as often in the
  open, SLAM then goes on with the odometry; with the stock setting it turns the
  robot until something matches, and that can be the wrong lamp.

#### When something does not work

- **Nav2 stopped, or the robot stands still after you switched to RViz or another
  window.** If the ROS 2 link panel shows the switch "Keep running when this tab
  is hidden", World keeps running behind other windows (tested on Chrome and
  Chromium on Linux). If the panel does not show it, keep the World tab visible
  while Nav2 runs: a hidden tab pauses the simulation, and Nav2 then shuts down
  after about 4 s. Nav2 that `world_nav2_launch.py` started waits
  instead, and goes on when the page does.
- **On Humble the robot drives on and on, past the goal**: the goal was given with
  `frame_id: base_link`. Nav2 of Humble counts it from the robot again each time it
  plans. `ros2 run xparo go_ahead 2` gives the same goal in `map`.
- **Nav2 refuses a goal** (error 204 on Jazzy, or `The goal ... is off the global
  costmap`): it is farther away than half the costmap window. Raise `width` and
  `height`, as above.
- **A goal ends early, and the terminal says `Timed out while waiting for action
  server to acknowledge goal request`**: your own settings file still has Nav2's
  `default_server_timeout: 20` (in `bt_navigator`). World's clock moves one frame
  of the page at a time, so 20 ms is too short on a busy computer. Set it to 1000,
  as xparo's files do.
- **The terminal repeats `Timed out waiting for transform` or `waiting for`
  `/clock`**: the World page is not connected. Open the link and press **Start**.
- **The page is connected, and the terminal still repeats `Invalid frame ID
  "map"`**: SLAM is not running. `world_nav2_launch.py` makes sure that it is.
  slam_toolbox's own launch file on Jazzy sometimes leaves it configured but not
  active; then `ros2 lifecycle set /slam_toolbox activate` starts it (type it again
  when it answers `Node not found`).
- **On a hill the robot stops, or Nav2 says it arrived and it did not.** World's
  lidar looks level. Where the ground climbs 4 % it sees the ground itself 5 m
  ahead, as a wall that moves with the robot, and SLAM believes that wall. Add
  `slam:=false` for such places: then World sends the robot's true position. From
  about 8 % on Nav2's planner stops before that wall too: take a flatter way.
- **rosbridge runs in a Docker container**: there it must listen on the
  container's own address, or nothing outside reaches it. Add
  `rosbridge_address:=0.0.0.0` to the command, and publish the port to your own
  computer only: `docker run -p 127.0.0.1:9090:9090 ...`. With plain
  `-p 9090:9090` everybody in your network could drive the robot.
- **A simulator that really runs** (Gazebo publishing `/clock`) can't share the
  robot with the World: xparo says so and opens nothing, and the World's ROS 2
  bridge refuses to connect.
- **Not all packages at once?** `rosdep` knows them too:
  `cd ~/xparo_ws && XPARO_WORLD=1 rosdep install --from-paths src --ignore-src -y`.
  Without `XPARO_WORLD=1` it leaves them out, so that a robot in the field does
  not get 600 MB of Nav2 with an update of xparo.

#### The World link

- `use_sim_time:=true` puts xparo in sim mode (`world_nav2_launch.py` sets it);
  the xparo node itself stays on wall time. Without it, xparo still notices a
  `robot_state_publisher` running on sim time.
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
- The page takes two choices from what runs in your graph: with
  `robot_state_publisher` it leaves the URDF's joint frames out of `/tf`, with
  `slam_toolbox` or `amcl` it leaves out `map` → `odom`. The ROS 2 link panel
  shows both ("off") and lets you change them.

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

A new project's first robot model brings the example task *Example:
patrol A, B and back* and its places. xparo opens the World with it picked when
you add its name to the command:

```bash
ros2 launch xparo world_nav2_launch.py xparo_project_id:=<your-project-id> xparo_stage:=development \
  urdf:=package://nav2_minimal_tb4_description/urdf/standard/turtlebot4.urdf.xacro \
  xparo_task:="Example: patrol A, B and back"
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
  World by enough to explain it (an open street gives SLAM little to match),
  it sends the place again where that map has it now, at most 3 goals, then
  fails and says how far off the robot is. The run's report has `resent` (goals
  sent again) and `drift_m` (how far from the place the robot was at the first
  "arrived").
  If not, Nav2 stopped within its own goal tolerance, which is looser than
  the task's: the action fails (with SLAM's map after one goal again, since
  SLAM may still correct `map` → `odom` just after Nav2's last check) and
  says so. Tighten `xy_goal_tolerance` (FollowPath's `general_goal_checker`;
  0.25 m in Nav2's default params) or raise the task's `tolerance`.
- What that is worth, in our run of the example patrol on 24 December 2026: the
  TurtleBot 4 reached all 3 places without a second goal, 0.13 to 0.26 m off. The
  TurtleBot 3 needed one on 2 of 3: it stood 0.86 m and 3.69 m from the place
  when Nav2 said "arrived", and ended 0.17 to 0.45 m off.
- **Only World's own task does this.** A goal you send yourself, from RViz or from
  your own node, ends where SLAM's map has the place. World cannot correct it:
  compare `/xparo/ground_truth` (the robot's true position) with your goal.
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
- rosbridge must run a World goal in a thread of its own
  (`send_action_goals_in_new_thread`, and `call_services_in_new_thread` for
  service calls). `world_nav2_launch.py` sets both. Do you start rosbridge
  yourself? From Jazzy on both are true by default; Humble's rosbridge has them on
  false, and then a goal holds everything World sends (`/clock`, `/tf`, `/scan`)
  until it has ended, and a cancel waits. Say it there:
  `ros2 launch rosbridge_server rosbridge_websocket_launch.xml address:=127.0.0.1 send_action_goals_in_new_thread:=true call_services_in_new_thread:=true`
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
sudo apt install -y ros-$ROS_DISTRO-ros2-control ros-$ROS_DISTRO-ros2-controllers
```

topic_based_ros2_control may have no apt package for your ROS 2
(`apt-cache policy ros-$ROS_DISTRO-topic-based-ros2-control` prints nothing then);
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

Then, with rosbridge and xparo running (terminal 1: the command of "Test in
XPARO World" with `nav2:=false slam:=false rviz:=false` and without `urdf:=`) and
the World connected (it publishes `/clock`; on sim time the controllers wait for it),
on sim time, each long-running command in its own terminal:

```bash
# 2. robot_state_publisher with your model
ros2 run robot_state_publisher robot_state_publisher --ros-args -p use_sim_time:=true \
  -p robot_description:="$(xacro my_robot.urdf.xacro)"

# 3. controller_manager with the World as its hardware (this terminal needs the
#    workspace that has topic_based_ros2_control, or it can't load the plugin)
source ~/ros2_ws/install/setup.bash
ros2 run controller_manager ros2_control_node --ros-args --params-file my_controllers.yaml

# 4. the controllers, then a check and two commands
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

### ROS 2 versions

The commands above take your version from `$ROS_DISTRO`, which
`source /opt/ros/<version>/setup.bash` sets. xparo itself was tested on:

| ROS 2 | Ubuntu | Notes |
|---|---|---|
| Jazzy | 24.04 | Everything works. |
| Lyrical, Rolling | 26.04 | Everything works. |
| Kilted | 24.04 | Everything works except recording ROS bags from the dashboard: Kilted's rosbag2 recorder has no Record service, so `record_bags:=true` starts no recorder and the node says so once at start. |
| Humble | 22.04 | As Kilted (Humble's rosbag2 never had the service). |
| Foxy (end of life) | 20.04 | As Humble, and C++ custom behaviour-tree nodes are not available (they need BehaviorTree.CPP 4, which Foxy doesn't have). |

C++ custom nodes need `ros-$ROS_DISTRO-behaviortree-cpp` and `nlohmann-json3-dev`;
JavaScript custom nodes need Node.js (`node`). Neither is needed for anything else.

XPARO World as the simulator, December 2026:

| ROS 2 | The link: topics, `/clock`, `/tf`, `/cmd_vel` | A World task through Nav2 | `world_nav2_launch.py` |
|---|---|---|---|
| Jazzy | works | works | works |
| Humble | works | works with this launch file's rosbridge (the two settings above) | works |
| Kilted | works | rosbridge passes it on; not tested with Nav2 | not tested, uses Jazzy's settings |
| Lyrical, Rolling | works | not tested | not tested, uses Jazzy's settings |
| Foxy (end of life) | works | not possible: its rosbridge has no actions | its Nav2 is too old; `nav2:=false` not tested |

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
- The robot's synced data is kept inside the venv. Keep the venv, and never
  install with `sudo pip`. A second copy of its credential is in
  `~/.config/xparo`. When both are gone, the server refuses the robot until the
  project Owner presses **Reset robot sign-in** (Robots Fleet, the robot,
  **Power**).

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
