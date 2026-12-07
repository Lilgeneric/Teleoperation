"""Recorded Quest pose -> actual ROS IK node -> seven proposed joints. No CAN."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import pinocchio as pin
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from scipy.spatial.transform import Rotation
import yaml
from ament_index_python.packages import get_package_share_directory

root=Path(__file__).resolve().parents[1]
config=root/'QuestArmTeleop/src/oculus_reader/config/arm_ik_pose_node.nero.yaml'
cfg=yaml.safe_load(config.read_text())['/**']['ros__parameters']
package=Path(get_package_share_directory('agx_arm_description'))
model=pin.buildModelFromUrdf(str(package/cfg['urdf_relative_path']))
locked=[model.getJointId(n) for n in ['gripper','gripper_joint1','gripper_joint2']]
model=pin.buildReducedModel(model,locked,np.zeros(model.nq));data=model.createData()
q=np.asarray(json.loads((root/'reports/connection_latest.json').read_text())['results'][1]['joint_angles_rad'])
pin.forwardKinematics(model,data,q)
tool=np.eye(4);tool[:3,:3]=Rotation.from_euler('xyz',cfg['tool_pre_rot_rpy']).as_matrix();tool[:3,3]=cfg['tool_translation_xyz']
initial=data.oMi[model.getJointId('joint7')].homogeneous@tool
packets=[json.loads(line) for line in (root/'reports/quest_input_verified.jsonl').read_text().splitlines()]
adj=np.asarray([[0,0,-1,0],[-1,0,0,0],[0,1,0,0],[0,0,0,1]],dtype=float)
right=np.eye(4);right[:3,:3]=Rotation.from_euler('xyz',[-np.pi,0,-np.pi/2]).as_matrix()
arm=np.eye(4);arm[:3,:3]=Rotation.from_euler('xyz',[-1.5708,0,0]).as_matrix()
def corrected(index):return adj@np.asarray(packets[index]['transforms']['r'])@right@arm
target=initial@np.linalg.inv(corrected(0))@corrected(5)
quat=Rotation.from_matrix(target[:3,:3]).as_quat()
log=(root/'reports/ik_ros_node.log').open('w')
process=subprocess.Popen(['ros2','run','oculus_reader','arm_ik_pose_node.py','--ros-args',
    '--params-file',str(config),'-p','pose_stamped_topic:=/teleop/verification/target',
    '-p','feedback_joint_topic:=/teleop/verification/feedback',
    '-p','pin_joint_status_topic:=/teleop/verification/proposed','-p','enable_collision_check:=true'],
    stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
rclpy.init();node=Node('ik_software_verification');received=[]
feedback=node.create_publisher(JointState,'/teleop/verification/feedback',10)
poses=node.create_publisher(PoseStamped,'/teleop/verification/target',10)
subscription=node.create_subscription(JointState,'/teleop/verification/proposed',lambda m:received.append(list(m.position)),10)
started=time.monotonic()
try:
    while time.monotonic()-started<12 and len(received)<5:
        state=JointState();state.name=[f'joint{i}' for i in range(1,8)];state.position=q.tolist();state.header.stamp=node.get_clock().now().to_msg();feedback.publish(state)
        if time.monotonic()-started>1:
            pose=PoseStamped();pose.header.stamp=node.get_clock().now().to_msg()
            pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=map(float,target[:3,3])
            pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w=map(float,quat)
            poses.publish(pose)
        rclpy.spin_once(node,timeout_sec=0.1)
finally:
    node.destroy_node()
    if rclpy.ok():rclpy.shutdown()
    if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
    try:process.wait(timeout=5)
    except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=3)
    log.close()
passed=len(received)>=5 and all(len(q)==7 and np.isfinite(q).all() for q in received) and process.returncode==0
result={'passed':bool(passed),'input_source':'recorded real Quest sample, replayed for software verification',
        'received_joint_messages':len(received),'sample_joints_rad':received[-1] if received else None,
        'CAN_opened':False,'motor_commands_sent':False,'node_exit':process.returncode}
(root/'reports/ik_ros_smoke.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))
raise SystemExit(0 if passed else 1)
