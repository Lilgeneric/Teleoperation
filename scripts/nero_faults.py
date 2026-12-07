"""Passive, immutable NERO drive-fault evidence and site motion inhibition.

This module has no CAN sender and never clears a controller fault.
"""
import copy
import math
import struct
import threading
import time

FOC_BITS = ('voltage_too_low', 'motor_overheating', 'driver_overcurrent',
            'driver_overheating', 'collision_status', 'driver_error_status',
            'driver_enable_status', 'stall_status')
FAULT_BITS = tuple(name for name in FOC_BITS if name != 'driver_enable_status')


def motion_inhibit_reason(config, channel):
    entries = config.get('motion_inhibit_channels', {})
    if not isinstance(entries, dict):
        return 'invalid motion_inhibit_channels configuration'
    return entries.get(channel)


def decode_driver_frame(joint, payload, timestamp, now):
    """Decode the official 0x261..0x267 low-speed feedback layout."""
    if joint not in range(1, 8) or len(payload) != 8:
        raise ValueError('expected joint1..7 and eight feedback bytes')
    voltage, driver_temp, motor_temp, code, current = struct.unpack('>HhbBH', payload)
    flags = {name: bool(code & (1 << bit)) for bit, name in enumerate(FOC_BITS)}
    return {'joint': joint, 'frame_id': hex(0x260 + joint), 'raw': payload.hex(),
            'foc_status_code': code, 'foc_status_hex': f'0x{code:02x}',
            'kernel_timestamp_s': timestamp if math.isfinite(timestamp) else None,
            'receive_wall_time_s': now, 'voltage_V': voltage / 10.,
            'driver_C': driver_temp, 'motor_C': motor_temp, 'bus_current_A': current / 1000.,
            'flags': flags, 'active_faults': [name for name in FAULT_BITS if flags[name]]}


class DriveFault(RuntimeError):
    def __init__(self, snapshot):
        self.snapshot = snapshot
        fault = snapshot['first_fault']
        super().__init__(f"joint {fault['joint']} drive fault: "
                         f"{', '.join(fault['active_faults'])} ({fault['foc_status_hex']})")


class DriverFaultMonitor:
    """Latch the first raw drive fault, even if a later packet clears its bits."""
    def __init__(self, wall_time=time.time):
        self.wall_time = wall_time
        self.lock = threading.Lock()
        self.latest = {}
        self.first_fault = None

    def observe(self, frame):
        aid = frame.arbitration_id
        if (aid not in range(0x261, 0x268) or frame.is_extended_id
                or frame.is_remote_frame or frame.is_error_frame or frame.is_fd
                or len(frame.data) != 8):
            return
        packet = decode_driver_frame(aid - 0x260, bytes(frame.data), frame.timestamp, self.wall_time())
        with self.lock:
            self.latest[packet['joint']] = packet
            if self.first_fault is None and packet['active_faults']:
                self.first_fault = packet

    def snapshot(self):
        with self.lock:
            return copy.deepcopy({'first_fault': self.first_fault, 'latest_drives': self.latest})

    @property
    def faulted(self):
        with self.lock:
            return self.first_fault is not None

    def raise_if_fault(self):
        with self.lock:
            has_fault = self.first_fault is not None
        if has_fault:
            raise DriveFault(self.snapshot())
