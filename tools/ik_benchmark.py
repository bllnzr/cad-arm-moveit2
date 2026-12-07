#!/usr/bin/env python3
"""Benchmark MoveIt 2 inverse kinematics and motion planning for rob_rnd_2.

Start the MoveIt demo first (RViz optional):
    ros2 launch rob_rnd_2_moveit_config demo.launch.py use_rviz:=false
Then, in a sourced terminal:
    python3 tools/ik_benchmark.py --samples 500 --out results/ik_benchmark.json

Method
  1. Sample random arm configurations (joints uniform in [-pi, pi]) and keep the
     collision-free ones (/check_state_validity).
  2. For each, get the TCP pose with forward kinematics (/compute_fk). Every
     target is therefore reachable by construction.
  3. Ask /compute_ik for that pose from a *different* random seed, with
     collision checking on, and verify the answer with forward kinematics.
  4. Plan from the home pose to a subset of the configurations with OMPL
     (/plan_kinematic_path) and record success and planning time.
"""
import argparse
import json
import math
import statistics
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest, RobotState
from moveit_msgs.srv import GetMotionPlan, GetPositionFK, GetPositionIK, GetStateValidity
from rclpy.node import Node
from sensor_msgs.msg import JointState

ARM = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
GROUP, TIP, FRAME = "arm", "tcp", "base_link"


def state(q):
    rs = RobotState()
    rs.joint_state = JointState(name=ARM + ["claw_joint"], position=list(map(float, q)) + [0.0])
    return rs


def quat_angle(a, b):
    d = abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w)
    return math.degrees(2 * math.acos(min(1.0, d)))


class Bench(Node):
    def __init__(self):
        super().__init__("ik_benchmark")
        self.fk = self.create_client(GetPositionFK, "/compute_fk")
        self.ik = self.create_client(GetPositionIK, "/compute_ik")
        self.valid = self.create_client(GetStateValidity, "/check_state_validity")
        self.plan = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        for c in (self.fk, self.ik, self.valid, self.plan):
            if not c.wait_for_service(timeout_sec=30.0):
                raise RuntimeError(f"service {c.srv_name} not available; is move_group running?")

    def call(self, client, req):
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        return fut.result()

    def is_valid(self, q):
        req = GetStateValidity.Request(robot_state=state(q), group_name=GROUP)
        return self.call(self.valid, req).valid

    def tcp_pose(self, q):
        req = GetPositionFK.Request(fk_link_names=[TIP], robot_state=state(q))
        req.header.frame_id = FRAME
        return self.call(self.fk, req).pose_stamped[0]

    def solve_ik(self, pose, seed, timeout):
        req = GetPositionIK.Request()
        req.ik_request.group_name = GROUP
        req.ik_request.ik_link_name = TIP
        req.ik_request.robot_state = state(seed)
        req.ik_request.avoid_collisions = True
        req.ik_request.pose_stamped = pose
        req.ik_request.timeout.nanosec = int(timeout * 1e9)
        t0 = time.perf_counter()
        res = self.call(self.ik, req)
        dt = time.perf_counter() - t0
        if res.error_code.val != 1:
            return None, dt
        js = res.solution.joint_state
        return [js.position[js.name.index(n)] for n in ARM], dt

    def plan_to(self, q_goal, planner, time_limit):
        r = MotionPlanRequest()
        r.group_name = GROUP
        r.pipeline_id = "ompl"
        r.planner_id = planner
        r.allowed_planning_time = time_limit
        r.num_planning_attempts = 1
        r.start_state = state([0.0] * 6)
        r.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=float(v), tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0)
            for n, v in zip(ARM, q_goal)])]
        t0 = time.perf_counter()
        res = self.call(self.plan, GetMotionPlan.Request(motion_plan_request=r)).motion_plan_response
        return res.error_code.val == 1, time.perf_counter() - t0, len(res.trajectory.joint_trajectory.points)


def pct(xs, p):
    return float(np.percentile(xs, p)) if xs else float("nan")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--samples", type=int, default=500)
    ap.add_argument("--ik-timeout", type=float, default=0.1, help="seconds per IK request")
    ap.add_argument("--plans", type=int, default=100, help="number of planning queries")
    ap.add_argument("--planner", default="RRTConnect")
    ap.add_argument("--plan-time", type=float, default=5.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()

    rclpy.init()
    node = Bench()
    rng = np.random.default_rng(a.seed)

    targets, tried = [], 0
    while len(targets) < a.samples:
        q = rng.uniform(-math.pi, math.pi, 6)
        tried += 1
        if node.is_valid(q):
            targets.append(q)
    valid_frac = len(targets) / tried
    print(f"{len(targets)} collision-free configurations ({valid_frac:.1%} of {tried} random samples)")

    ok, times, pos_err, rot_err = 0, [], [], []
    for q in targets:
        pose = node.tcp_pose(q)
        sol, dt = node.solve_ik(pose, rng.uniform(-math.pi, math.pi, 6), a.ik_timeout)
        times.append(dt * 1000)
        if sol is None:
            continue
        got = node.tcp_pose(sol)
        e_p = math.dist((pose.pose.position.x, pose.pose.position.y, pose.pose.position.z),
                        (got.pose.position.x, got.pose.position.y, got.pose.position.z)) * 1000
        pos_err.append(e_p)
        rot_err.append(quat_angle(pose.pose.orientation, got.pose.orientation))
        ok += 1
    ik = {
        "requests": len(targets), "solved": ok, "success_rate": ok / len(targets),
        "time_ms_median": statistics.median(times), "time_ms_p95": pct(times, 95),
        "pos_err_mm_max": max(pos_err) if pos_err else None,
        "rot_err_deg_max": max(rot_err) if rot_err else None,
        "timeout_s": a.ik_timeout,
    }
    print("IK:", json.dumps(ik, indent=1))

    plans = []
    for q in targets[: a.plans]:
        plans.append(node.plan_to(q, a.planner, a.plan_time))
    succ = [p for p in plans if p[0]]
    plan = {
        "queries": len(plans), "planner": a.planner, "success_rate": len(succ) / max(1, len(plans)),
        "time_s_median": statistics.median([p[1] for p in succ]) if succ else None,
        "time_s_p95": pct([p[1] for p in succ], 95),
        "allowed_time_s": a.plan_time,
    }
    print("Planning:", json.dumps(plan, indent=1))

    result = {"collision_free_fraction": valid_frac, "ik": ik, "planning": plan,
              "solver": "kdl_kinematics_plugin/KDLKinematicsPlugin", "seed": a.seed}
    if a.out:
        import pathlib
        pathlib.Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        pathlib.Path(a.out).write_text(json.dumps(result, indent=2))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
