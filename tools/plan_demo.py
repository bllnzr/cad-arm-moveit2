"""Plan the README demo with the running move_group and save the trajectories as JSON.

    ros2 launch rob_rnd_2_moveit_config demo.launch.py use_rviz:=false
    python3 tools/plan_demo.py demo.json 5

Adds a floor to the planning scene, picks three reachable TCP targets in front of the
robot, solves IK for each (seeded at the current state), plans with OMPL RRTConnect,
and closes/opens the claw at each target before returning home.
"""
import json, math, sys
import numpy as np, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (Constraints, JointConstraint, MotionPlanRequest, RobotState,
                             CollisionObject, PlanningScene)
from moveit_msgs.srv import GetMotionPlan, GetPositionFK, GetPositionIK, GetStateValidity, ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from sensor_msgs.msg import JointState
ARM=["joint_1","joint_2","joint_3","joint_4","joint_5","joint_6"]
rclpy.init(); n=Node('gif_plan')
cl={k:n.create_client(t,s) for k,t,s in [('fk',GetPositionFK,'/compute_fk'),('ik',GetPositionIK,'/compute_ik'),
    ('valid',GetStateValidity,'/check_state_validity'),('plan',GetMotionPlan,'/plan_kinematic_path'),('scene',ApplyPlanningScene,'/apply_planning_scene')]}
for c in cl.values(): c.wait_for_service(timeout_sec=20)
def call(k,req):
    f=cl[k].call_async(req); rclpy.spin_until_future_complete(n,f); return f.result()
def st(q,claw=0.0):
    rs=RobotState(); rs.joint_state=JointState(name=ARM+['claw_joint'],position=list(map(float,q))+[claw]); return rs
# floor under the base (base disk bottom is at z = -0.263 m)
co=CollisionObject(); co.id='floor'; co.header.frame_id='base_link'; co.operation=CollisionObject.ADD
box=SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[6.0,6.0,0.02]); p=Pose(); p.position.x=0.5; p.position.y=1.0; p.position.z=-0.263-0.011; p.orientation.w=1.0
co.primitives=[box]; co.primitive_poses=[p]
ps=PlanningScene(is_diff=True); ps.world.collision_objects=[co]; print('floor added', call('scene',ApplyPlanningScene.Request(scene=ps)).success)
def tcp(q):
    r=GetPositionFK.Request(fk_link_names=['tcp'],robot_state=st(q)); r.header.frame_id='base_link'; return call('fk',r).pose_stamped[0]
def valid(q): return call('valid',GetStateValidity.Request(robot_state=st(q),group_name='arm')).valid
def ik(pose,seed):
    r=GetPositionIK.Request(); r.ik_request.group_name='arm'; r.ik_request.ik_link_name='tcp'; r.ik_request.robot_state=st(seed)
    r.ik_request.avoid_collisions=True; r.ik_request.pose_stamped=pose; r.ik_request.timeout.nanosec=int(0.2e9)
    res=call('ik',r)
    if res.error_code.val!=1: return None
    js=res.solution.joint_state; return [js.position[js.name.index(x)] for x in ARM]
def plan(q0,q1,group='arm',claw=0.0):
    r=MotionPlanRequest(); r.group_name=group; r.pipeline_id='ompl'; r.planner_id='RRTConnect'; r.allowed_planning_time=5.0
    r.max_velocity_scaling_factor=0.6; r.max_acceleration_scaling_factor=0.6; r.start_state=st(q0,claw)
    names=ARM if group=='arm' else ['claw_joint']
    r.goal_constraints=[Constraints(joint_constraints=[JointConstraint(joint_name=a,position=float(b),tolerance_above=1e-3,tolerance_below=1e-3,weight=1.0) for a,b in zip(names,q1)])]
    res=call('plan',GetMotionPlan.Request(motion_plan_request=r)).motion_plan_response
    assert res.error_code.val==1, res.error_code.val
    jt=res.trajectory.joint_trajectory
    return [dict(t=p.time_from_start.sec+p.time_from_start.nanosec*1e-9, q=dict(zip(jt.joint_names,p.positions))) for p in jt.points]
# choose targets: TCP well above the floor, in front of the robot, spread out
rng=np.random.default_rng(int(sys.argv[2]) if len(sys.argv)>2 else 3)
cands=[]
while len(cands)<150:
    q=rng.uniform(-math.pi,math.pi,6)
    if valid(q):
        pz=tcp(q).pose.position
        if 0.0<pz.x<1.3 and 0.9<pz.y<2.0 and 0.05<pz.z<1.1: cands.append((q,pz))
# pick three targets far apart
pick=[cands[0]]
for _ in range(2):
    d=[min(math.dist((c[1].x,c[1].y,c[1].z),(p[1].x,p[1].y,p[1].z)) for p in pick) for c in cands]
    pick.append(cands[int(np.argmax(d))])
home=[0.0]*6; cur=home; segs=[]; targets=[]
for q_t,_ in pick:
    pose=tcp(q_t)
    sol=ik(pose,cur)
    assert sol is not None
    traj=plan(cur,sol); segs.append(dict(kind='arm',points=traj,target=[pose.pose.position.x,pose.pose.position.y,pose.pose.position.z],
        quat=[pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w]))
    segs.append(dict(kind='claw',points=plan(sol,[-0.02],'claw',0.0),target=None)); 
    segs.append(dict(kind='claw',points=plan(sol,[0.0],'claw',-0.02),target=None))
    cur=sol
segs.append(dict(kind='arm',points=plan(cur,home),target=None))
json.dump(segs,open(sys.argv[1],'w'))
print('segments',len(segs),[round(s['points'][-1]['t'],2) for s in segs])
rclpy.shutdown()
