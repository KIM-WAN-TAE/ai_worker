# ROBOTIS AI Worker ROS 2 Packages

## ROS 2 package overview

Use the SG2 Gazebo launch to check the simulated follower before adding a teleoperation device or a learned policy. It brings the robot model, controllers and joint feedback into one ROS 2 session.

> **Example** · If the robot appears but its joint state never changes, inspect the active controllers and feedback topic before debugging the policy. A visible model alone only confirms that the description loaded.

## How it works

| Source by feature | What the code does |
| --- | --- |
| [Choose the model](ffw_description/) | Check the links, joints and joint names that the simulated follower exposes. |
| [Start simulation](ffw_bringup/launch/ffw_sg2_follower_ai_gazebo.launch.py) | Load the chosen world and robot description, spawn the follower and start its controllers. |
| [Add an input](ffw_teleop/) | Once joint states are available, choose the teleoperation path that matches the model and input device. |

**Fork and contribution** · The default branch tracks ROBOTIS packages. My work is on [SG2 relative teleoperation](https://github.com/KIM-WAN-TAE/ai_worker/tree/rl_intern_sg2) and [F2 waypoint planning](https://github.com/KIM-WAN-TAE/ai_worker/tree/rl_intern). Each branch includes its own run instructions.

[한국어 구조 설명](README.ko.md#시스템-아키텍처) · [Architecture](#system-architecture) · [Quick start](#quick-start)

## System architecture

[한국어](README.ko.md#시스템-아키텍처) · **English**

Seeing SG2 in Gazebo confirms that the model loaded. To check **whether the controller executed a command**, compare its target with the joint positions reported by the state broadcaster.

[![AI Worker · Checking SG2 commands and joint feedback in Gazebo](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>How each step works</summary>

1. **Build the scene** · The launch file selects a world and robot model. Gazebo spawns the follower from the links and joints defined in the robot description.
2. **Connect controllers** · The controller manager starts the joint-state broadcaster and arm controllers. Trajectories from teleoperation or a policy pass through the matching controller to simulated joints.
3. **Inspect feedback** · The broadcaster reports simulated joint values. If the robot is visible but stationary, check for fresh joint states and then confirm that commands reach the controller input topic.

</details>

<details>
<summary>View detailed flow · Mermaid</summary>

```mermaid
flowchart TD
    A["SG2 Gazebo launch"] --> B["Robot description"]
    B --> C["Simulated follower"]
    A --> D["Controller manager"]
    D -->|joint targets| C
    C -->|state| E["Joint state broadcaster"]
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class B,C,D operation
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
    class E result
```

</details>

<details>
<summary>Source files</summary>

[`ffw_sg2_follower_ai_gazebo.launch.py`](ffw_bringup/launch/ffw_sg2_follower_ai_gazebo.launch.py) · [`ffw_description/`](ffw_description/) · [`ffw_robot_manager.cpp`](ffw_robot_manager/src/ffw_robot_manager.cpp) · [`ffw_teleop/`](ffw_teleop/)

</details>

## Quick start

<details>
<summary>Get this branch</summary>

```bash
git clone --branch main --single-branch https://github.com/KIM-WAN-TAE/ai_worker.git
cd ai_worker
```

</details>

Run from the repository root.

```bash
colcon list --base-paths . --names-only
```

With ROS 2 and colcon installed, look for `ffw_bringup`, `ffw_description` and `ffw_robot_manager`. Package discovery does not launch drivers.

### Run the system

Install the matching ROS 2 and Gazebo dependencies in a workspace. Build with `colcon build --packages-up-to ffw_bringup`, run `source install/setup.bash`, then `ros2 launch ffw_bringup ffw_sg2_follower_ai_gazebo.launch.py`. In a second sourced terminal, inspect `ros2 topic list` for joint feedback.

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
