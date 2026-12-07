# CAD Arm · MoveIt 2

**From a Fusion 360 design to inverse kinematics and motion planning: a custom 6-DOF arm with a sliding claw, set up for MoveIt 2 on ROS 2 Humble and benchmarked against the live `move_group`.**

> **Master's project.** This was my M.tech project (2023). I designed the arm in Fusion 360,
> exported it to ROS 2, and set up MoveIt 2 for its inverse kinematics and motion
> planning. The RViz recording below is from that work. This repository is the
> cleaned-up, documented and benchmarked release of the project.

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
  <img alt="MSc project" src="https://img.shields.io/badge/MSc-project-8250df">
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
| Plan + execute on ros2_control mock hardware (`arm_controller`, `claw_controller`) | `pick`
