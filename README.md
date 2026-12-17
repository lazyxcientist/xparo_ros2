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

# 1. rosbridge, which the World page connects to
ros2 launch rosbridge_server rosbridge_websocket_launch.xml address:=127.0.0.1

# 2. the TurtleBot 4 with Nav2, SLAM and RViz, on sim time, without Gazebo
ros2 launch nav2_bringup tb4_simulation_launch.py use_simulator:=False slam:=True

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
- The link is only printed, not opened, over SSH, as root, in Docker or WSL,
  without a desktop, or with `xparo_open_browser:=false`. Open it on the
  machine that runs rosbridge: the page connects to `localhost:9090`.
- With `use_simulator:=False` the launch file still starts Gazebo's ROS bridge.
  Without Gazebo it sends nothing, and the World ignores it and supplies
  `/clock` itself. A simulator that really runs (Gazebo publishing `/clock`)
  can't share the robot with the World: xparo says so and opens nothing, and
  the World's ROS 2 bridge refuses to connect.
- The TurtleBot 3: `tb3_simulation_launch.py` with the same arguments. It
  also starts its Gazebo spawner, which waits for a Gazebo that never comes and
  logs `Requesting list of world names.` every 5 s until you stop the launch;
  that is harmless.

#### Without Nav2's simulation launch

For your own robot, or to start the pieces yourself: `robot_state_publisher`
and Nav2 on sim time, with rosbridge and xparo as above (terminals 1 and 3).
For the TurtleBot 4:

```bash
# robot_state_publisher with the TurtleBot 4's model, on sim time
ros2 run robot_state_publisher robot_state_publisher --ros-args -p use_sim_time:=true \
  -p robot_description:="$(xacro $(ros2 pkg prefix --share nav2_minimal_tb4_description)/urdf/standard/turtlebot4.urdf.xacro)"

# Nav2 with SLAM, on sim time (RViz: ros2 launch nav2_bringup rviz_launch.py use_sim_time:=True)
ros2 launch nav2_bringup bringup_launch.py slam:=True use_sim_time:=True
```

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
