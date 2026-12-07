#!/usr/bin/env python3
"""Timestamped observation recorder. This process never sends motor commands."""
import signal
from collections import Counter
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import subprocess
import time
import uuid

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import JointState, CompressedImage
from std_msgs.msg import Bool, String


class Recorder(Node):
    def __init__(self):
        super().__init__("dryrun_recorder")
        root = Path(os.environ["TELEOP_ROOT"])
        self.declare_parameter("output_root", str(root / "data"))
        episode = datetime.now().strftime("%Y%m%d_%H%M%S_") + uuid.uuid4().hex[:6]
        self.folder = Path(self.get_parameter("output_root").value) / episode
        self.folder.mkdir(parents=True, exist_ok=False)
        self.file = (self.folder / "events.jsonl").open("w", buffering=1)
        self.counts = Counter()
        self.image_counts = Counter()
        external = os.environ.get("TELEOP_EXTERNAL_CONTROL", "0") == "1"
        self.manifest = {
            "created_utc": datetime.now(timezone.utc).isoformat(),
            "mode": "external_control_observation" if external else "dry_run",
            "actions_applied_to_robot": None if external else False,
            "recorder_sent_motor_commands": False,
            "external_control_possible": external,
            "executed_commands": "See the matching live control events.jsonl; proposed ROS goals are not executed actions.",
            "quest_transport": {"mode": "wifi" if os.environ.get("QUEST_IP") else "usb",
                                "endpoint": os.environ.get("QUEST_IP", "") + ":5555" if os.environ.get("QUEST_IP") else None},
            "quest_connection": {"transport": "adb_tcp" if os.environ.get("QUEST_IP", "").strip() else "adb_usb",
                                 "ip": os.environ.get("QUEST_IP", "").strip() or None},
            "physical_side_mapping_confirmed": False, "tcp_extrinsics_calibrated": False,
            "timestamps": "host receipt wall clock and monotonic ns; ROS message headers retained",
            "vision_recorded": False,
            "description": "Quest inputs, observed arm feedback, proposed IK joints and gripper positions.",
            "repositories": {},
        }
        for name, path in {"QuestArmTeleop":root/"QuestArmTeleop", "pyAgxArm":root/"pyAgxArm"}.items():
            self.manifest["repositories"][name] = subprocess.check_output(
                ["git", "-C", str(path), "rev-parse", "HEAD"], text=True).strip()
        self.subscriptions_ = []
        self.manifest["cameras"] = json.loads((root/"config/cameras.json").read_text())
        for camera in self.manifest["cameras"]:
            name = camera["name"]
            (self.folder / "images" / name).mkdir(parents=True)
            self.subscriptions_.append(self.create_subscription(
                CompressedImage, f"/teleop/dryrun/cameras/{name}/image_raw/compressed",
                lambda msg, name=name: self.record_image(name, msg), 20))
        topics = {
            "/teleop/dryrun/quest/left_handle_pose": PoseStamped,
            "/teleop/dryrun/quest/right_handle_pose": PoseStamped,
            "/teleop/dryrun/quest/quest_buttons": String,
        }
        for arm in ("arm_a", "arm_b"):
            base = f"/teleop/dryrun/{arm}"
            topics.update({
                base+"/feedback/joint_states": JointState,
                base+"/feedback/tcp_pose": PoseStamped,
                base+"/feedback/status": String,
                base+"/feedback/link": String,
                base+"/target_pose": PoseStamped,
                base+"/proposed_joint_states": JointState,
                base+"/proposed_joint_states_collision": Bool,
                base+"/proposed_gripper": JointState,
            })
        for topic, kind in topics.items():
            self.subscriptions_.append(self.create_subscription(
                kind, topic, lambda msg, topic=topic: self.record(topic, msg), 100))
        site_file = root/"config/live_site.json"
        if site_file.exists():
            site = json.loads(site_file.read_text())
            self.manifest["physical_side_mapping_confirmed"] = bool(site.get("mapping_confirmed"))
            self.manifest["physical_mapping_viewer_facing_robot"] = site.get("physical_mapping_viewer_facing_robot")
        self.timer = self.create_timer(2.0, self.update_manifest)
        self.update_manifest()
        self.get_logger().info(f"Dry-run data: {self.folder}")

    def record(self, topic, msg):
        self.file.write(json.dumps({
            "host_wall_time_ns": time.time_ns(), "host_monotonic_ns": time.monotonic_ns(),
            "topic": topic, "message": message_to_ordereddict(msg),
        }, ensure_ascii=False, allow_nan=False) + "\n")
        self.counts[topic] += 1

    def update_manifest(self):
        self.manifest["topic_counts"] = dict(self.counts)
        self.manifest["image_counts"] = dict(self.image_counts)
        tmp = self.folder / "manifest.json.tmp"
        tmp.write_text(json.dumps(self.manifest, ensure_ascii=False, indent=2) + "\n")
        tmp.replace(self.folder / "manifest.json")

    def record_image(self, name, msg):
        index = self.image_counts[name]
        relative = Path("images") / name / f"{index:08d}.jpg"
        (self.folder / relative).write_bytes(bytes(msg.data))
        topic = f"/teleop/dryrun/cameras/{name}/image_raw/compressed"
        self.file.write(json.dumps({
            "host_wall_time_ns": time.time_ns(), "host_monotonic_ns": time.monotonic_ns(),
            "topic": topic, "image_path": str(relative), "format": msg.format,
            "header": message_to_ordereddict(msg.header),
        })+"\n")
        self.image_counts[name] += 1
        self.counts[topic] += 1
        self.manifest["vision_recorded"] = True

    def destroy_node(self):
        self.update_manifest()
        self.file.close()
        return super().destroy_node()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Recorder()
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
