# ROBOTIS AI Worker ROS 2 Packages

## F2 · Bimanual waypoint planning

An operator edits left and right arm waypoints, checks the interpolated path and controls when a planned segment may be published.

**Fork and contribution** · I updated the waypoint editor and packing start pose. The [F2 trajectory repository](https://github.com/KIM-WAN-TAE/f2-screw-insertion) provides the saved insertion approaches and their independent checks.

[`waypoint_telep_ui.py`](waypoint_telep/scripts/waypoint_telep_ui.py) · [`waypoint_curve_generator.py`](waypoint_telep/scripts/waypoint_curve_generator.py) · [`waypoint_telep.launch.py`](waypoint_telep/launch/waypoint_telep.launch.py)

## System architecture

Preview is the default. The curve tests check interpolation independently of the ROS graph. Joint feasibility and physical clearance still depend on the robot model and scene.

```mermaid
flowchart TD
    A["Left and right anchors"] --> B["Curve generator"]
    B --> C["Joint path preview"]
    C --> D{"Publishing enabled?"}
    D -->|No| E["Preview only"]
    D -->|Yes| F["Follower targets"]
```

## Quick start

<details>
<summary>Get this branch</summary>

```bash
git clone --branch rl_intern --single-branch https://github.com/KIM-WAN-TAE/ai_worker.git
cd ai_worker
```

</details>

Run from the repository root.

```bash
python3 -m pytest -q waypoint_telep/test/test_curve_generator.py
```

On Ubuntu with NumPy, PyKDL and pytest, expect 38 passing curve tests. These tests do not send robot commands.

### Run the system

Install the ROS 2 dependencies and build with `colcon build --packages-select waypoint_telep`. Run `source install/setup.bash`, then `ros2 launch waypoint_telep waypoint_telep.launch.py publish_enabled:=false ui_host:=127.0.0.1` for a local preview. Joint planning needs the robot state and TF tree. Keep publishing disabled until the joint limits and workcell clearance have been checked.

---

This repository contains the official ROS 2 packages for the ROBOTIS AI Worker platform. These packages provide the necessary interfaces and tools to control the robot, integrate with its sensors, and develop physical AI applications, including those utilizing frameworks like LeRobot. For detailed usage instructions, please refer to the documentation below.
  - [Documentation for AI Worker](https://ai.robotis.com/)

To learn more about the Physical AI Tools, visit:
  - [Physical AI Tools](https://github.com/ROBOTIS-GIT/physical_ai_tools)

To explore our open-source platforms in a simulation environment, visit:
  - [Simulation Models](https://github.com/ROBOTIS-GIT/robotis_mujoco_menagerie)

For usage instructions and demonstrations of the AI Worker, check out:
  - [Tutorial Videos](https://www.youtube.com/@ROBOTISOpenSourceTeam)

To access datasets and pre-trained models for our open-source platforms, see:
  - [AI Models & Datasets](https://huggingface.co/ROBOTIS)

To use the Docker image for running ROS packages and Physical AI tools with the AI Worker, visit:
  - [Docker Images](https://hub.docker.com/r/robotis/ros/tags)
