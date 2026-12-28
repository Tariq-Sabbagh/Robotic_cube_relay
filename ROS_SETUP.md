# Phase 2 ROS 2 setup and verification

These are manual instructions for setting up a workstation. The Phase 2 review confirmed Ubuntu 24.04.5 LTS (`noble`), amd64, UTF-8, system Python 3.12.3, and Webots R2025a at `/usr/local/webots`. Ubuntu Universe, `noble-updates`, and `noble-backports` were already enabled. The team has since reported completing the ROS setup and checks. Use a fresh Bash terminal and the system Python for the Ubuntu packages so the old lab virtual environment cannot mask Python imports.

In Zsh, replace the source commands in these examples with `/opt/ros/jazzy/setup.zsh` and the matching `install/setup.zsh` for any built workspace.

## What we take from the TA guide

The nine-page guide builds a one-way ROS 2 conversation. A Python publisher sends a `std_msgs/msg/String` on a timer, and a subscriber handles matching messages in a callback. It also shows how to build a Python package, make it discoverable, and inspect live topics. [TA publisher/subscriber guide](../ros2_publisher_subscriber_descriptive_guide.pdf)

| Guide pages | What to understand | Where it applies |
| --- | --- | --- |
| 1–3 | Nodes identify running participants. A topic names a channel. Endpoints share a message type and compatible quality-of-service settings. An `ament_python` package has an outer package root and an inner Python module. | Verify that ROS communication and imports work on their own before adding the simulator. |
| 3–5 | The publisher’s timer constructs and sends a message. The subscriber’s callback receives it. Spinning processes these events. The sample’s integer depth of 10 controls retained history. | In Webots, keep callbacks short and handle pending ROS work within the driver’s tick. The guide’s one-second interval and queue depth are exercise settings. Choose the relay settings in the handoff phase. |
| 5–7 | Entry points connect `ros2 run` names to Python functions. `package.xml` declares dependencies. `colcon` builds an overlay that each terminal must source after the Jazzy base. | Learn packaging in a separate practice workspace. Use the same concepts for the project’s own package and its Webots driver bindings. |
| 7–9 | `node list`, `topic info`, `topic echo`, and `interface show` help distinguish missing nodes, wrong types, mismatched endpoints, and absent data. Topics support ongoing messages. Services and actions serve other interaction styles. | Inspect both relay directions and tie each reported phase to observed custody or clearance. The existing two status topics suit the single-cube relay. |

## 1. Confirm the machine and add the ROS package source

Run the read-only checks first.

```bash
. /etc/os-release
printf 'Ubuntu %s (%s)\n' "$VERSION_ID" "$VERSION_CODENAME"
dpkg --print-architecture
locale charmap
/usr/bin/python3 --version
```

Expect Ubuntu `24.04 (noble)`, `amd64`, `UTF-8`, and Python `3.12.x` on this workstation. On another machine, follow the Jazzy documentation for its OS before using these package commands. [Official Jazzy Ubuntu instructions](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/Ubuntu-Install-Debs.rst)

On this workstation start with the following Noble package. This adds the ROS repository configuration and signing material. The command uses the published `1.3.0` asset verified during the review. For a newer release, select its `ros2-apt-source` asset ending in `.noble_all.deb` and use the exact downloaded filename. Run the install line only after the download succeeds. [Official release](https://github.com/ros-infrastructure/ros-apt-source/releases/tag/1.3.0), [ROS repository instructions](https://raw.githubusercontent.com/ros2/ros2_documentation/jazzy/source/Installation/_Apt-Repositories.rst)

```bash
curl -fL -o /tmp/ros2-apt-source_1.3.0.noble_all.deb https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.noble_all.deb
```

Once the download succeeds, register the repository and check the package candidate.

```bash
sudo dpkg -i /tmp/ros2-apt-source_1.3.0.noble_all.deb
sudo apt update
apt-cache policy ros-jazzy-ros-base
```

**Check before moving on.** The policy output should list a Noble install candidate. If it says `Candidate: (none)`, review the preceding APT output and the repository setup. On a different Noble machine where Universe is disabled, use the official repository instructions to enable it. If the machine is behind on normal Ubuntu updates, review `apt list --upgradable` and bring it up to date using the usual Ubuntu update process before installing ROS.

## 2. Install and source ROS 2 Jazzy

Use the base package for this project. It provides the communication libraries and CLI used below. Webots is already installed on this workstation. [Official Jazzy package options](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/Ubuntu-Install-Debs.rst#install-ros-2)

```bash
sudo apt install ros-jazzy-ros-base
source /opt/ros/jazzy/setup.bash
printenv ROS_DISTRO
ros2 --help
/usr/bin/python3 -c 'import rclpy; from std_msgs.msg import String; print(String())'
ros2 interface show std_msgs/msg/String
```

**Check before moving on.** Expect `jazzy`, the ROS CLI help, a successful Python import, and the message field `string data`. A `source` command sets the environment for the current shell. Source Jazzy again in each fresh terminal used for these tests.

## 3. Prove a topic works in two terminals

Use a harmless test topic before writing any package or starting Webots. In terminal A, publish a string at one message per second. [Official ROS 2 topic tools](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Topics/Understanding-ROS2-Topics.rst)

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic pub --rate 1 /cube_relay_phase2/check std_msgs/msg/String "{data: 'Phase 2 OK'}"
```

In terminal B, source Jazzy and subscribe to the same topic.

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /cube_relay_phase2/check std_msgs/msg/String
```

**Check before moving on.** Terminal B should receive `Phase 2 OK` repeatedly. While both run, use a third sourced terminal for `ros2 node list` and `ros2 topic info /cube_relay_phase2/check --verbose`. Identify the publisher, subscriber, type, and endpoint QoS. Stop the test with Ctrl+C in both terminals. If traffic is missing, check the exact topic and type, whether both processes are running, and whether both shells use matching ROS versions, discovery configuration, and `ROS_DOMAIN_ID` values.

## 4. Work through the TA’s Python exercise

After confirming the CLI test, install the development tools for building ROS packages and use a scratch workspace. Leave the project’s planned `cube_relay_project/ros_ws` for the actual robot work.

```bash
sudo apt install ros-dev-tools
source /opt/ros/jazzy/setup.bash
command -v colcon
mkdir -p ~/ros2_phase2_ws/src
cd ~/ros2_phase2_ws/src
ros2 pkg create phase2_topics --build-type ament_python --dependencies rclpy std_msgs
```

Work through sections 5–8 of the [TA guide](../ros2_publisher_subscriber_descriptive_guide.pdf) in the inner `phase2_topics` module. Use `phase2_topics` for the package and module names in the example, and check that the `publisher` and `subscriber` entry points point to each module’s `main` function. Confirm the dependencies in `package.xml` and keep the generated script installation paths in `setup.cfg`.

Build from the workspace root after the exercise files are in place.

```bash
cd ~/ros2_phase2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select phase2_topics
source install/setup.bash
ros2 pkg executables phase2_topics
```

In each fresh exercise terminal, source `/opt/ros/jazzy/setup.bash` and then `~/ros2_phase2_ws/install/setup.bash`. Run `ros2 run phase2_topics publisher` in one and `ros2 run phase2_topics subscriber` in the other. The expected evidence is the same counter messages at both ends and a matching observation from `ros2 topic echo /robot_topic`.

**Check before moving on.** Change the publisher’s text or its timer period, rebuild, and explain what changes in the subscriber output. Each member should be able to explain what the timer does, when a callback runs, how the entry point is found, and why sourcing only Jazzy cannot discover the team’s practice package. If a node fails to run, check the successful build, terminal overlay, package name, and entry point in that order.

## 5. Add the Webots driver after the ROS-only checks

Start from a fresh Jazzy-only terminal so the exercise overlay is out of the way. Query the driver candidate first. Cyberbotics release `2025.0.0` targets Webots R2025a, and ROS publishes a Jazzy Noble build in that release series. If APT reports a different upstream version, compare its requirements with the installed Webots release before installing it. [Webots ROS 2 release](https://github.com/cyberbotics/webots_ros2/releases/tag/2025.0.0), [Jazzy package status](https://repo.ros2.org/status_page/ros_jazzy_default.html)

```bash
source /opt/ros/jazzy/setup.bash
apt-cache policy ros-jazzy-webots-ros2-driver
```

Once the candidate is confirmed, install the driver package and record both versions.

```bash
sudo apt install ros-jazzy-webots-ros2-driver
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix webots_ros2_driver
dpkg-query -W ros-jazzy-webots-ros2-driver
export ROS2_WEBOTS_HOME=/usr/local/webots
cat "$ROS2_WEBOTS_HOME/resources/version.txt"
```

**Check before moving on.** The driver package should be discoverable and the version file should show `R2025a`. These checks establish package availability and the selected Webots path. Set `ROS2_WEBOTS_HOME` again in any fresh terminal that launches the future test. When the team reviews and schedules that test, use a minimal scene with two distinctly named robot bindings. Read one named device on each robot, exchange harmless status, and verify that pause and reset behave as expected. Keep command handling local to each robot, and service ROS callbacks without a blocking spin inside the Webots tick. [Webots Python driver tutorial](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Advanced/Simulators/Webots/Setting-Up-Simulation-Webots-Basic.rst), [R2025a driver path lookup](https://raw.githubusercontent.com/cyberbotics/webots_ros2/2025.0.0/webots_ros2_driver/webots_ros2_driver/utils.py)

## Phase 2 review record

Record the ROS distribution, Python version, Webots release, driver package version, evidence of the CLI topic test and the Python exercise, and the result of the two-bindings test once it is run. Before proceeding to the arena phase, review those results together. The TA exercise teaches the communication and packaging mechanics. Phase 8 applies them to the two directional robot topics and checks stale, repeated, and missing handoff messages against real simulator observations.
