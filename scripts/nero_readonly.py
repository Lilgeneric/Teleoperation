#!/usr/bin/env python3
"""NERO transport/feedback check. No enable, motion, reset or mode-switch API.

Default: passive reception only. --query-firmware permits only the exact
official firmware query frame (standard CAN 0x4AF, payload 01).
"""
import argparse
from collections import Counter
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import subprocess
import sys
import threading
import time

from pyAgxArm import (
    AgxArmFactory, ArmModel, NeroFW,
    create_agx_arm_config, resolve_firmware_profile,
)

ROOT = Path(__file__).resolve().parents[1]
EXPECTED = {0x2A1, 0x2A5, 0x2A6, 0x2A7, 0x2A9}


class ReadOnlySendGuard:
    def __init__(self, sender, allow_firmware=False):
        self.sender = sender
        self.allow_firmware = allow_firmware
        self.sent = []
        self.blocked = []

    def __call__(self, frame, timeout=None):
        entry = {"id": hex(frame.arbitration_id), "data": bytes(frame.data).hex()}
        allowed = (
            self.allow_firmware and frame.arbitration_id == 0x4AF
            and bytes(frame.data) == b"\x01"
            and not frame.is_extended_id and not frame.is_remote_frame
            and not frame.is_error_frame and not frame.is_fd
        )
        if not allowed:
            self.blocked.append(entry)
            raise PermissionError(f"Read-only CAN guard blocked frame: {entry}")
        result = self.sender(frame, timeout=timeout)
        self.sent.append(entry)
        return result


def connect_guarded(channel, profile, allow_firmware=False, interface="socketcan",
                    rx_ids=None, receive_observer=None):
    if interface == "socketcan":
        # Reject a missing/DOWN/misconfigured interface before any SDK
        # receiver thread or firmware request is created.
        validate_transport(channel)
    cfg = create_agx_arm_config(
        robot=ArmModel.NERO, firmeware_version=profile,
        interface=interface, channel=channel,
    )
    arm = AgxArmFactory.create_arm(cfg)
    try:
        # Source reviewed: opening the transport does not send any CAN frame.
        # Install the send guard before starting any SDK background threads.
        arm.connect(start_read_thread=False)
        context = arm.get_context()
        comm = context.get_comm()
        guard = ReadOnlySendGuard(comm.send, allow_firmware)
        comm.send = guard
        if rx_ids is not None:
            # Kernel/socket-local filtering only. Does not change controller
            # push settings or send application frames on the CAN bus.
            comm.recv_bus.set_filters([{'can_id': aid, 'can_mask': 0x7FF, 'extended': False}
                                       for aid in rx_ids])
        if receive_observer is not None:
            context.register_parser_packet_fun(receive_observer)
        context.start_th()
        return arm, guard
    except BaseException:
        arm.disconnect()
        raise


def discover():
    return sorted(p.name for p in Path("/sys/class/net").iterdir()
                  if (p / "type").is_file() and (p / "type").read_text().strip() == "280")


def validate_transport(channel):
    details = json.loads(subprocess.check_output(
        ["ip", "-j", "-details", "-statistics", "link", "show", "dev", channel], text=True
    ))[0]
    if details.get("link_type") != "can":
        raise RuntimeError(f"{channel} is not a CAN interface")
    if "UP" not in details.get("flags", []):
        raise RuntimeError(f"{channel} is DOWN. Run: sudo bash {ROOT}/scripts/configure_can.sh {channel}")
    data = details.get("linkinfo", {}).get("info_data", {})
    if data.get("bittiming", {}).get("bitrate") != 1000000:
        raise RuntimeError(f"{channel} bitrate is not 1000000")
    if data.get("state") == "BUS-OFF":
        raise RuntimeError(f"{channel} is BUS-OFF")
    return details


def probe(channel, duration=5.0, query_firmware=False, profile=NeroFW.DEFAULT,
          interface="socketcan"):
    result = {"channel": channel, "interface": interface, "profile": profile,
              "firmware": None, "transmitted_frames": [], "blocked_frames": [],
              "feedback_verified": False}
    if interface == "socketcan":
        result["transport_before"] = validate_transport(channel)
    arm = None
    guard = None
    try:
        if query_firmware:
            arm, guard = connect_guarded(channel, NeroFW.DEFAULT, True, interface)
            try:
                firmware = arm.get_firmware(timeout=3.0, min_interval=0.0)
                if not firmware or not firmware.get("software_version"):
                    raise RuntimeError("No firmware response; verify power and CAN wiring")
                result["firmware"] = firmware
                profile = resolve_firmware_profile(ArmModel.NERO, firmware["software_version"])
                result["profile"] = profile
            finally:
                result["transmitted_frames"].extend(guard.sent)
                result["blocked_frames"].extend(guard.blocked)
                arm.disconnect()
                arm = None
                guard = None

        arm, guard = connect_guarded(channel, profile, False, interface)
        lock = threading.Lock()
        counts = Counter()
        last_seen = {}

        def observe(frame):
            if frame.is_error_frame or frame.is_remote_frame:
                return
            with lock:
                counts[frame.arbitration_id] += 1
                last_seen[frame.arbitration_id] = time.monotonic()

        arm.get_context().register_parser_packet_fun(observe)
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            if arm.has_comm_error():
                raise RuntimeError(str(arm.get_comm_error()))
            time.sleep(0.05)

        now = time.monotonic()
        with lock:
            result["received_ids"] = {hex(k): v for k, v in sorted(counts.items())}
            result["missing_or_stale_ids"] = [hex(k) for k in sorted(EXPECTED)
                if counts[k] < 2 or now - last_seen.get(k, 0) > 1.0]
        angles = arm.get_joint_angles()
        status = arm.get_arm_status()
        if angles is not None:
            result["joint_angles_rad"] = list(angles.msg)
            result["joint_angles_deg"] = [round(math.degrees(v), 4) for v in angles.msg]
        if status is not None:
            result["arm_status"] = {
                key: int(getattr(status.msg, key)) for key in
                ("ctrl_mode", "arm_status", "mode_feedback", "teach_status", "motion_status", "err_code")
            }
        # This getter only reads cached drive feedback; it does not enable joints.
        result["joint_enabled_feedback"] = arm.get_joints_enable_status_list()
        result["feedback_verified"] = bool(
            not result["missing_or_stale_ids"] and angles is not None
            and len(angles.msg) == 7 and all(math.isfinite(v) for v in angles.msg)
            and status is not None
        )
        result["controller_fault_present"] = bool(status is not None and (
            int(status.msg.arm_status) != 0 or int(status.msg.err_code) != 0))
    except Exception as error:
        result["error"] = str(error)
    finally:
        if guard is not None:
            result["transmitted_frames"].extend(guard.sent)
            result["blocked_frames"].extend(guard.blocked)
        if arm is not None:
            arm.disconnect()
        result["motion_or_enable_frames_sent"] = 0
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--channels", nargs="+", help="CAN interface names; default: discover CAN interfaces")
    parser.add_argument("--duration", type=float, default=5.0)
    parser.add_argument("--query-firmware", action="store_true")
    parser.add_argument("--profile", choices=("default", "v111", "v112", "v120", "v121"), default="default")
    parser.add_argument("--output", type=Path, default=ROOT / "reports" / "connection_latest.json")
    args = parser.parse_args()
    if not 0.2 <= args.duration <= 60:
        parser.error("--duration must be between 0.2 and 60 seconds")
    report = {"time_utc": datetime.now(timezone.utc).isoformat(),
              "mode": "firmware_query_and_passive_feedback" if args.query_firmware else "passive_only",
              "results": []}
    channels = args.channels or discover()
    for channel in channels:
        try:
            result = probe(channel, args.duration, args.query_firmware, args.profile)
        except Exception as error:
            result = {"channel": channel, "feedback_verified": False, "error": str(error),
                      "transmitted_frames": [], "motion_or_enable_frames_sent": 0}
        report["results"].append(result)
        print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
    if not channels:
        report["error"] = "No CAN interface detected"
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
    print(f"Report: {args.output}")
    return 0 if channels and all(r["feedback_verified"] for r in report["results"]) else 2


if __name__ == "__main__":
    sys.exit(main())
