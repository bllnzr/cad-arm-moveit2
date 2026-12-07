# CAD Arm · MoveIt 2

**From a Fusion 360 design to inverse kinematics and motion planning: a custom 6-DOF arm with a sliding claw, set up for MoveIt 2 on ROS 2 Humble and benchmarked against the live `move_group`.**

<p align="center">
  <img src="docs/img/demo.gif" width="640" alt="The custom arm, rendered from its CAD meshes, reaching three IK targets planned by MoveIt 2 with OMPL RRTConnect and closing its claw at each">
</p>

<p align="center">
  <img src="docs/img/rviz_demo.gif" width="560" alt="MoveIt Motion Planning in RViz: dragging the interactive IK marker moves the orange goal arm, then the plan is executed">
  <br><sub>Interactive IK in RViz: drag the target, MoveIt solves the goal pose (orange), then plans and executes.</sub>
</p>

<p align="center">
  <img alt="ROS 2 Humble" src="https://img.shields.io/badge/ROS%202-Humble-22314E">
  <img alt="MoveIt 2" src="https://img.shields.io/badge/MoveIt%202-2.5-1f6feb">
  <img alt="ros2_control" src="https://img.shields.io/badge/ros2__control-mock%20hardware-1f6feb">
  <img alt="Fusion 360" src="https://img.shields.io/badge/CAD-Fusion%20360-F58220">
  <img alt="License MIT" src="https://img.shields.io/badge/license-MIT-lightgrey">
</p>

`rob_rnd_2` is a custom arm designed in Fusion 360 and exported with
[fusion2urdf](https://github.com/syuntoku14/fusion2urdf). It has an unusual
kinematic layout: the first joint pitches the whole arm about a horizontal axis,
and the yaw joint sits third in the chain. Because no vendor IK exists for a design
like this, a general solver has to cope with it. This repository turns the raw CAD
export into a working MoveIt 2 setup: a clean URDF with a defined tool point, a
semantic description, KDL inverse kinematics, OMPL planning and ros2_control
trajectory execution. Every part was checked against a running `move_group`.

## Results

The benchmark below ran against the live `move_group` from this repository
([`tools/ik_benchmark.py`](tools/ik_benchmark.py); raw numbers in
[`results/ik_benchmark.json`](results/ik_benchmark.json)).

| Test | Result |
|---|---|
| **IK success** (KDL, collision-aware, random seed, 100 ms timeout) | **975 / 1000 = 97.5 %** |
| IK solve time (service round trip) | median **3.5 ms**, p95 32 ms |
| IK accuracy (solution checked with forward kinematics) | worst case **0.010 mm**, **0.0006°** |
| **Motion planning** (OMPL RRTConnect, home → collision-free goal) | **200 / 200 = 100 %**, median 21 ms |
| Plan + execute on ros2_control mock hardware (`arm_controller`, `claw_controller`) | `pick` → open claw → `home`: all succeed |
| Self-collision matrix (FCL, 20,000 random samples) | identical to the original MoveIt Setup Assistant result |

Every IK target is reachable by construction: it is the TCP pose of a random,
collision-free configuration. The solver starts from a different random seed each
time. Only **21 %** of uniformly random joint configurations are collision-free,
because the arm's joints are continuous and fold easily into themselves. Real joint
limits would raise that number; see [Known limitations](#known-limitations).

## From CAD to MoveIt

```mermaid
flowchart LR
  F["Fusion 360<br/>assembly"] -->|fusion2urdf| U["URDF + STL meshes"]
  U -->|"cleanup:<br/>joint names, tcp frame, limits"| D["rob_rnd_2_description"]
  D --> S["SRDF<br/>arm + claw groups,<br/>collision matrix"]
  S --> M["rob_rnd_2_moveit_config<br/>KDL · OMPL · ros2_control"]
  M --> G["move_group"]
  G -->|/compute_ik · /plan_kinematic_path| B["benchmark + demo"]
  G -->|FollowJointTrajectory| C["arm_controller<br/>claw_controller<br/>(mock hardware)"]
```

| Element | Value |
|---|---|
| Planning group `arm` | chain `base_link` → `tcp`, joints `joint_1` … `joint_6` (all continuous) |
| Group `claw` | `claw_joint`, prismatic, −0.025 m (closed, 4 mm gap) … +0.03 m (open, 59 mm gap) |
| End effector | `claw`, attached at `tcp`, midway between the jaws 10 mm behind the fingertips; approach direction is +y |
| Named states | `home` (all zero), `pick` (from the original Setup Assistant session), `open`, `closed` |
| IK solver | `kdl_kinematics_plugin/KDLKinematicsPlugin`, 5 ms search resolution, 50 ms default timeout |
| Planners | OMPL (RRTConnect default, every OMPL planner available in RViz), CHOMP and Pilz pipelines loaded |
| Execution | ros2_control `mock_components/GenericSystem`, position command interfaces, `JointTrajectoryController` × 2 |

## Quick start

**Requirements:** ROS 2 Humble with MoveIt 2 (`sudo apt install ros-humble-moveit`)
and ros2_control (`ros-humble-ros2-control ros-humble-ros2-controllers`).

```bash
mkdir -p ~/arm_ws/src && cd ~/arm_ws/src
git clone https://github.com/bllnzr/cad-arm-moveit2.git
cd ~/arm_ws
rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash
```

**Look at the robot** with joint sliders:

```bash
ros2 launch rob_rnd_2_description display.launch.py
```

**Plan and execute in RViz.** Drag the interactive marker at the TCP, or pick a
named goal (`pick`, `home`), then press *Plan & Execute*:

```bash
ros2 launch rob_rnd_2_moveit_config demo.launch.py
```

**Reproduce the benchmark**, with the demo running (add `use_rviz:=false` to run it
headless):

```bash
python3 src/cad-arm-moveit2/tools/ik_benchmark.py --samples 1000 --plans 200 --out results.json
```

## Repository layout

```
rob_rnd_2_description/          URDF (xacro), STL meshes from Fusion 360, RViz viewer
  urdf/rob_rnd_2.urdf.xacro
  launch/display.launch.py
rob_rnd_2_moveit_config/        MoveIt 2 config (Humble, moveit_configs_utils)
  config/rob_rnd_2.srdf           groups, named states, end effector, collision matrix
  config/kinematics.yaml          KDL IK
  config/ompl_planning.yaml       OMPL planners per group
  config/joint_limits.yaml        velocity/acceleration limits for time parameterisation
  config/rob_rnd_2.ros2_control.xacro, ros2_controllers.yaml, moveit_controllers.yaml
  launch/demo.launch.py           move_group + RViz + ros2_control mock hardware
tools/
  ik_benchmark.py                 IK + planning benchmark against a live move_group
  collision_matrix.py             FCL self-collision matrix (Setup Assistant equivalent)
  plan_demo.py, render_demo.py    plan the demo with MoveIt, render it from the CAD meshes
results/ik_benchmark.json
```

## What changed from the raw CAD export

* **Joint names.** The three joints named `Revolute 23`, `Revolute 25` and `Slider 22`
  are renamed `joint_3`, `joint_4` and `claw_joint`. Names with spaces break
  ros2_control and controller spawning.
* **A `tcp` frame** is added between the jaws, so IK targets mean "put the gripper
  here", not "put the wrist link origin here".
* **The claw is its own group.** The original planning group mixed the prismatic claw
  joint into the IK chain, so the solver could "reach" by sliding the jaw. The arm and
  the claw are now separate groups, and the claw is declared as the end effector.
* **ros2_control matches the controllers.** The URDF used effort command interfaces
  with a Gazebo-only plugin, while the trajectory controller asked for position. Both
  now use position on mock hardware, so `demo.launch.py` executes trajectories.
* **Cleanup.** Stale ROS 1 launch files and a controller config copied from a FANUC
  example were removed. Velocity and acceleration limits were added for
  time-parameterisation. The claw's speed limit was changed from fusion2urdf's
  default of 100 m/s to 0.05 m/s.

## Known limitations

* **No joint position limits.** Every arm joint is continuous because the CAD export
  had none. Add the real mechanical limits in the URDF before running on hardware.
* **Placeholder speeds.** The values in `joint_limits.yaml` (1–1.5 rad/s) are
  placeholders, not actuator data.
* **Simulated execution only.** Trajectories run on ros2_control mock hardware. A
  Gazebo (gazebo_ros2_control) bringup and a real hardware interface are not
  included yet.
* **KDL is the only solver benchmarked.** `pick_ik` or TRAC-IK may do better on the
  2.5 % of poses KDL misses within its time budget.
* **No floor in the default scene.** The planning scene doesn't include one unless you
  add it; `tools/plan_demo.py` shows how.

## Roadmap

- [ ] Mechanical joint limits from the CAD design, then re-run the benchmark
- [ ] Gazebo bringup with `gazebo_ros2_control`, and later a real hardware interface
- [ ] Compare KDL, pick_ik and TRAC-IK on the same target set
- [ ] Cartesian paths and MoveIt Servo teleoperation
- [ ] Pick-and-place demo with the MoveIt Task Constructor

## Related projects

* [meca500-ik-clone](https://github.com/bllnzr/meca500-ik-clone): cloning a closed-source industrial-robot IK with imitation learning
* [meca500-isaaclab-reach](https://github.com/bllnzr/meca500-isaaclab-reach): GPU-parallel RL reaching in Isaac Lab
* [isaac-ros2-slam](https://github.com/bllnzr/isaac-ros2-slam): Isaac Sim + ROS 2 SLAM and localisation

## License

MIT, © 2023-2026 Bilal Nazeer; see [LICENSE](LICENSE). The URDF and meshes were
generated with [fusion2urdf](https://github.com/syuntoku14/fusion2urdf) (MIT,
© 2018 Toshinori Kitamura).
