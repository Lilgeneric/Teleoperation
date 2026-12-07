"""Quest -> pose delta -> NERO IK -> diagnostic recorder, without hardware control nodes."""
import os
import json
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node


def generate_launch_description():
    package = get_package_share_directory("oculus_reader")
    parameters = os.path.join(package, "config", "arm_ik_pose_node.nero.yaml")
    nodes = [Node(
        package="oculus_reader", executable="pub_pose.py", name="quest_pose",
        namespace="/teleop/dryrun/quest", output="screen",
        parameters=[{"ros_to_arm_rpy": [-1.5708, 0.0, 0.0]}],
        remappings=[("/tf", "/teleop/dryrun/tf")],
    )]
    for label, hand, channel, start, stop, trigger in (
        ("arm_a", "right", "can0", "A", "B", "rightTrig"),
        ("arm_b", "left", "can1", "X", "Y", "leftTrig"),
    ):
        base = f"/teleop/dryrun/{label}"
        nodes.extend([
            Node(package="oculus_reader", executable="dryrun_feedback.py",
                 name=f"{label}_feedback", namespace=base, output="screen",
                 parameters=[{"can_port": channel}]),
            Node(package="oculus_reader", executable="pub_delta_pose.py",
                 name=f"{label}_delta", namespace=base, output="screen",
                 parameters=[{
                     "hand_name": hand,
                     "handle_pose_topic": f"/teleop/dryrun/quest/{hand}_handle_pose",
                     "feedback_tcp_pose_topic": base + "/feedback/tcp_pose",
                     "delta_pose_topic": base + "/target_pose",
                     "control_joint_topic": base + "/proposed_gripper",
                     "start_button": start, "stop_button": stop, "trigger_axis": trigger,
                 }]),
            Node(package="oculus_reader", executable="arm_ik_pose_node.py",
                 name=f"{label}_ik", namespace=base, output="screen",
                 parameters=[parameters, {
                     "pose_stamped_topic": base + "/target_pose",
                     "feedback_joint_topic": base + "/feedback/joint_states",
                     "pin_joint_status_topic": base + "/proposed_joint_states",
                     "enable_collision_check": True,
                 }]),
        ])
    nodes.append(Node(package="oculus_reader", executable="dryrun_recorder.py",
                      name="recorder", namespace="/teleop/dryrun", output="screen"))
    cameras_node = Node(package="oculus_reader", executable="rgb_cameras.py", name="rgb_cameras",
                        namespace="/teleop/dryrun/cameras", output="screen")
    nodes.extend([cameras_node, RegisterEventHandler(OnProcessExit(
        target_action=cameras_node, on_exit=[EmitEvent(event=Shutdown(reason="RGB capture process exited"))]))])
    return LaunchDescription(nodes)
