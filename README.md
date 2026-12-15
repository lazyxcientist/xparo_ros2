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

### Send your robot model (optional)

Add `xparo_urdf:=<path to your .urdf or .xacro>` (or `package://your_pkg/urdf/robot.urdf.xacro`,
or `xparo_urdf:=auto` when `robot_state_publisher` runs) and xparo sends the URDF and the meshes it
names to your project. It sends it again only when the URDF, a file it includes or a mesh changes,
and sends nothing while `xparo_urdf` is empty (the default). xacro arguments go in
`xparo_urdf_args:="name:=value other:=value"` (a .xacro needs `sudo apt install ros-jazzy-xacro`).
Only mesh files (.stl .obj .dae .glb .gltf .bin) are
ever read besides the URDF itself. A mesh the website refuses is left out (the log names its path) and
the rest is still sent; it is sent again once you change that file. A model the website refuses as a
whole is offered again when the URDF or a mesh changes, not on every start.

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
  health, ROS bag recording, ROS parameters and ads. `--urdf` takes a file;
  `--urdf auto` needs ROS 2 (it reads `/robot_description`).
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
