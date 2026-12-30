# ROBOTIS AI Worker ROS 2 Packages

## SG2 · Operator handoff

Use this branch when an operator needs to correct a policy mid-task without first moving the handheld leader to match the follower.

> **Example** · Suppose the operator takes over just above a screw. The follower’s current pose becomes the starting point. Moving the leader from there changes the target relative to that pose.

## How it works

| Source by feature | What the code does |
| --- | --- |
| [Capture a reference](official_relative_teleop/scripts/compatibility_bridge.py) | Check the selected source and freshness of measured feedback before forwarding relative motion. |
| [Select commands](ffw_bringup/ffw_bringup/command_source_arbiter.py) | Route the active source to the follower so that policy and operator targets do not compete. |
| [Test a path](waypoint_telep/scripts/waypoint_curve_generator.py) | Generate an interpolated path separately to check its shape before testing a live handoff. |

**Fork and contribution** · I integrated relative teleoperation, camera zoom and command arbitration. The [isolated SG2 timing example](https://github.com/KIM-WAN-TAE/sg2-screw-insertion) exercises policy delays separately.

[한국어 구조 설명](README.ko.md#시스템-아키텍처) · [Architecture](#system-architecture) · [Quick start](#quick-start)

## System architecture

[한국어](README.ko.md#시스템-아키텍처) · **English**

Reusing an old manual target would include motion that occurred under automatic control. The bridge **refreshes the reference from measured joints** while idle and cancels pending manual motion before switching back.

[![SG2 · Synchronizing joint references during manual takeover](docs/architecture/system.svg)](docs/architecture/system.svg)

<details>
<summary>How each step works</summary>

1. **Synchronize the reference** · The bridge reads joint feedback and the active source. While waiting, it refreshes the reference from recent measurements so an old teleoperation target is not replayed.
2. **Select the source** · Convert leader displacement into arm targets. The arbiter receives policy and manual inputs separately and checks the validity and freshness of the arm commands required by the requested mode.
3. **Execute and return** · Selected targets reach the follower and measured joints return to the bridge. When returning to automatic control, cancel pending manual motion before switching the source.

</details>

<details>
<summary>View detailed flow · Mermaid</summary>

```mermaid
flowchart TD
    A["Mini Leader"] --> B["Relative pose bridge"]
    B --> C{"Active command source"}
    D["Policy targets"] --> C
    C -->|selected target| E["SG2 follower"]
    E -->|measured pose| B
    classDef source fill:#f3f7fb,stroke:#96b9de,color:#18324e,stroke-width:2px
    class A,D source
    classDef operation fill:#e0eaf5,stroke:#709fd2,color:#18324e,stroke-width:2px
    class B operation
    classDef decision fill:#bdd3ea,stroke:#3c7bbe,color:#162d46,stroke-width:2px
    class C decision
    classDef result fill:#22466d,stroke:#22466d,color:#ffffff,stroke-width:2px
    class E result
```

</details>

<details>
<summary>Source files</summary>

[`compatibility_bridge.py`](official_relative_teleop/scripts/compatibility_bridge.py) · [`command_source_arbiter.py`](ffw_bringup/ffw_bringup/command_source_arbiter.py) · [`waypoint_curve_generator.py`](waypoint_telep/scripts/waypoint_curve_generator.py) · [`waypoint_telep.launch.py`](waypoint_telep/launch/waypoint_telep.launch.py)

</details>

## Quick start

<details>
<summary>Get this branch</summary>

```bash
git clone --branch rl_intern_sg2 --single-branch https://github.com/KIM-WAN-TAE/ai_worker.git
cd ai_worker
```

</details>

Run from the repository root.

```bash
python3 -m pytest -q waypoint_telep/test/test_curve_generator.py
```

On Ubuntu with NumPy, PyKDL and pytest, expect 38 passing curve tests. These tests do not send robot commands.

### Run the system

Install the ROS 2 dependencies and build with `colcon build --packages-select waypoint_telep`. Run `source install/setup.bash`, then `ros2 launch waypoint_telep waypoint_telep.launch.py publish_enabled:=false ui_host:=127.0.0.1` for a local preview. Joint planning needs the robot state and TF tree. For handoff integration, inspect the [Mini Leader launch arguments](official_relative_teleop/launch/mini_sg2.launch.py) and confirm source selection with the hardware bridge disabled first.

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
