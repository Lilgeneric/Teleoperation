#!/usr/bin/env python3
"""Publish observed NERO state only; every CAN send passes the query-only guard."""
import signal
import json
import os
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import String

ROOT = Path(os.environ["TELEOP_ROOT"])
sys.path.insert(0, str(ROOT / "scripts"))
from nero_readonly import connect_guarded, validate_transport
from pyAgxArm import ArmModel, NeroFW, resolve_firmware_profile


class Feedback(Node):
    def __init__(self):
        super().__init__("dryrun_feedback")
        self.declare_parameter("can_port", "can1")
        self.declare_parameter("tcp_offset", [0.1755, 0.0, -0.0235, 0.0, 0.0, 0.0])
        self.channel = str(self.get_parameter("can_port").value)
        self.offset = list(self.get_parameter("tcp_offset").value)
        self.arm = None
        self.guard = None
        self.previous_stamp = None
        self.last_update = 0.0
        self.initial_error = None
        self.firmware = None
        self.tx_audit = []
        self.joints = self.create_publisher(JointState, "feedback/joint_states", 10)
        self.tcp = self.create_publisher(PoseStamped, "feedback/tcp_pose", 10)
        self.status = self.create_publisher(String, "feedback/status", 10)
        self.link = self.create_publisher(String, "feedback/link", 10)
        try:
            validate_transport(self.channel)
            arm, guard = connect_guarded(self.channel, NeroFW.DEFAULT, True)
            try:
                self.firmware = arm.get_firmware(timeout=2.0)
                self.tx_audit = list(guard.sent)
            finally:
                arm.disconnect()
            if not self.firmware:
                raise RuntimeError("No firmware response; no arm state will be fabricated")
            profile = resolve_firmware_profile(ArmModel.NERO, self.firmware["software_version"])
            self.arm, self.guard = connect_guarded(self.channel, profile, False)
            self.get_logger().info(f"Read-only CAN connected: {self.channel}, {self.firmware}")
        except Exception as error:
            self.initial_error = str(error)
            self.get_logger().warning(f"{self.channel}: {error}")
        self.timer = self.create_timer(0.02, self.tick)
        self.health_timer = self.create_timer(1.0, self.health)

    def tick(self):
        if self.arm is None:
            return
        angles = self.arm.get_joint_angles()
        if angles is None or angles.timestamp == self.previous_stamp:
            return
        self.previous_stamp = angles.timestamp
        self.last_update = time.monotonic()
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.get_namespace().strip("/") + "_base"
        msg.name = [f"joint{i}" for i in range(1, 8)]
        msg.position = list(angles.msg)
        self.joints.publish(msg)
        pose = self.arm.get_flange_pose()
        if pose is not None:
            transform = np.eye(4)
            transform[:3, :3] = Rotation.from_euler("xyz", pose.msg[3:]).as_matrix()
            transform[:3, 3] = pose.msg[:3]
            tool = np.eye(4)
            tool[:3, :3] = Rotation.from_euler("xyz", self.offset[3:]).as_matrix()
            tool[:3, 3] = self.offset[:3]
            result = transform @ tool
            quat = Rotation.from_matrix(result[:3, :3]).as_quat()
            tcp = PoseStamped()
            tcp.header = msg.header
            tcp.pose.position.x, tcp.pose.position.y, tcp.pose.position.z = map(float, result[:3, 3])
            tcp.pose.orientation.x, tcp.pose.orientation.y, tcp.pose.orientation.z, tcp.pose.orientation.w = map(float, quat)
            self.tcp.publish(tcp)
        status = self.arm.get_arm_status()
        if status is not None:
            data = {key: int(getattr(status.msg, key)) for key in
                    ("ctrl_mode", "arm_status", "err_code", "motion_status")}
            data["joint_enabled"] = self.arm.get_joints_enable_status_list()
            self.status.publish(String(data=json.dumps(data)))

    def health(self):
        self.link.publish(String(data=json.dumps({
            "channel": self.channel, "read_only": True, "firmware": self.firmware,
            "physical_side_confirmed": False,
            "tcp_calibrated_on_this_platform": False,
            "feedback_fresh": self.arm is not None and time.monotonic() - self.last_update < 0.5,
            "error": self.initial_error,
            "transmitted_frames": self.tx_audit,
            "blocked_frames": list(self.guard.blocked) if self.guard is not None else [],
        })))

    def destroy_node(self):
        if self.arm is not None:
            self.arm.disconnect()
        return super().destroy_node()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Feedback()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # The ROS launcher can forward SIGINT after the terminal already delivered it.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
