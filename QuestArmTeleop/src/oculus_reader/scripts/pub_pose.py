#!/usr/bin/env python3
import signal
from oculus_reader import OculusReader
from transformations import quaternion_from_matrix
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import PoseStamped, TransformStamped
from math import sin, cos
import numpy as np
import json
from std_msgs.msg import String

def xyzrpy2Mat(x, y, z, roll, pitch, yaw):
    cr, sr = cos(roll), sin(roll)
    cp, sp = cos(pitch), sin(pitch)
    cy, sy = cos(yaw), sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, sy * sr + cy * sp * cr, x],
        [sy * cp, cy * cr + sy * sp * sr, sy * sp * cr - cy * sr, y],
        [-sp, cp * sr, cp * cr, z],
        [0.0, 0.0, 0.0, 1.0],
    ])
    
class OculusPublisher(Node):
    def __init__(self):
        super().__init__("pub_pose_node")
        self.declare_parameter("publish_rate_hz", 100.0)
        self.declare_parameter("parent_frame_id", "vr_device")
        self.declare_parameter("ros_to_arm_rpy", [-np.pi / 2, 0.0, 0.0])
        self.declare_parameter("ros_to_arm_xyz", [0.0, 0.0, 0.0])

        self.right_handle_pose_pub = self.create_publisher(PoseStamped, "right_handle_pose", 1)
        self.left_handle_pose_pub = self.create_publisher(PoseStamped, "left_handle_pose", 1)
        self.br = TransformBroadcaster(self)
        self.buttons_pub = self.create_publisher(String, "quest_buttons", 10)
        self._last_sequence = -1
        
        # self.oculus_reader = OculusReader(ip_address='192.168.124.2')    #  WIFI连接
        self.oculus_reader = OculusReader()  # USB连接

        self.parent_frame_id = str(self.get_parameter("parent_frame_id").value)
        publish_rate_hz = float(self.get_parameter("publish_rate_hz").value)
        ros_to_arm_rpy = self.get_parameter("ros_to_arm_rpy").value
        ros_to_arm_xyz = self.get_parameter("ros_to_arm_xyz").value
        if len(ros_to_arm_rpy) != 3 or len(ros_to_arm_xyz) != 3:
            raise ValueError("ros_to_arm_rpy/ros_to_arm_xyz must have exactly 3 elements")

        self.adj_mat = np.array([
            [0.0, 0.0, -1.0, 0.0],
            [-1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ], dtype=float)
        
        self.r_adj = xyzrpy2Mat(0, 0, 0, -np.pi, 0, -np.pi / 2)  # 将手柄坐标系调整到与ROS一致
        
        self.ros_to_arm_mat = xyzrpy2Mat(
            float(ros_to_arm_xyz[0]),
            float(ros_to_arm_xyz[1]),
            float(ros_to_arm_xyz[2]),
            float(ros_to_arm_rpy[0]),
            float(ros_to_arm_rpy[1]),
            float(ros_to_arm_rpy[2]),
        )

        # 复用消息对象，降低循环内内存分配
        self.right_tf_msg = TransformStamped()
        self.left_tf_msg = TransformStamped()
        self.right_pose_msg = PoseStamped()
        self.left_pose_msg = PoseStamped()
        self.right_tf_msg.header.frame_id = self.parent_frame_id
        self.right_tf_msg.child_frame_id = "right_controller"
        self.left_tf_msg.header.frame_id = self.parent_frame_id
        self.left_tf_msg.child_frame_id = "left_controller"
        self.right_pose_msg.header.frame_id = self.parent_frame_id
        self.left_pose_msg.header.frame_id = self.parent_frame_id

        self.timer = self.create_timer(1.0 / max(publish_rate_hz, 1.0), self._timer_callback)

    def _correct_to_ros(self, transform):
        
        if transform.shape != (4, 4):
            raise ValueError("Input transform must be a 4x4 numpy array.")

        transform = self.adj_mat @ transform
        """OpenXR → ROS 坐标系转换（X前向、Y左向、Z上向）"""
        transform = np.dot(transform, self.r_adj)
        """将ROS坐标系转换为机械臂末端坐标系"""
        transform = np.dot(transform, self.ros_to_arm_mat)
        return transform

    def _publish_transform(self, transform, pose_pub, tf_msg, pose_msg, now):
        """通用发布函数（左右手柄共用）"""
        translation = transform[:3, 3]
        quat = quaternion_from_matrix(transform)

        tf_msg.header.stamp = now
        tf_msg.transform.translation.x = float(translation[0])
        tf_msg.transform.translation.y = float(translation[1])
        tf_msg.transform.translation.z = float(translation[2])
        tf_msg.transform.rotation.x = float(quat[0])
        tf_msg.transform.rotation.y = float(quat[1])
        tf_msg.transform.rotation.z = float(quat[2])
        tf_msg.transform.rotation.w = float(quat[3])
        self.br.sendTransform(tf_msg)

        # 同时发布 PoseStamped
        pose_msg.header.stamp = now
        pose_msg.pose.position.x = float(translation[0])
        pose_msg.pose.position.y = float(translation[1])
        pose_msg.pose.position.z = float(translation[2])
        pose_msg.pose.orientation.x = float(quat[0])
        pose_msg.pose.orientation.y = float(quat[1])
        pose_msg.pose.orientation.z = float(quat[2])
        pose_msg.pose.orientation.w = float(quat[3])
        pose_pub.publish(pose_msg)

    def _timer_callback(self):
        if self.oculus_reader.get_data_age() > 0.3:
            return
        sequence = self.oculus_reader.get_packet_sequence()
        if sequence == self._last_sequence:
            return
        self._last_sequence = sequence
        transformations, buttons = self.oculus_reader.get_transformations_and_buttons()
        button_msg = String()
        button_msg.data = json.dumps({"sequence": sequence, "buttons": buttons})
        self.buttons_pub.publish(button_msg)
        r_transform = transformations.get('r')
        l_transform = transformations.get('l')
        if r_transform is None or l_transform is None:
            return

        # 将坐标系转换为ROS标准（X朝前、Y朝左、Z朝上）
        # ps：需要将头显放平且手握手柄时摇杆面朝向自己才能确保遥操的跟手
        r_transform_ros = self._correct_to_ros(r_transform)
        l_transform_ros = self._correct_to_ros(l_transform)
        now = self.get_clock().now().to_msg()

        self._publish_transform(
            r_transform_ros, self.right_handle_pose_pub, self.right_tf_msg, self.right_pose_msg, now
        )
        self._publish_transform(
            l_transform_ros, self.left_handle_pose_pub, self.left_tf_msg, self.left_pose_msg, now
        )

    def destroy_node(self):
        self.oculus_reader.stop()
        return super().destroy_node()

if __name__ == '__main__':
    rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
    publisher = OculusPublisher()
    try:
        rclpy.spin(publisher)
    except KeyboardInterrupt:
        pass
    finally:
        # The ROS launcher can forward SIGINT after the terminal already delivered it.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        publisher.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
