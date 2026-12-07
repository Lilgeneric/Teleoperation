import importlib.util
from pathlib import Path
import threading
import time
import uuid

import can
import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("nero_readonly", ROOT / "scripts/nero_readonly.py")
ro = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ro)


@pytest.mark.parametrize("aid,data", [(0x471,b"\x08\x02"),(0x151,b"\x01\x01"),
    (0x150,b"\x01"),(0x155,b"\x00"*8),(0x4AF,b"\x02")])
def test_guard_blocks_nonquery_frames(aid, data):
    sent = []
    guard = ro.ReadOnlySendGuard(lambda *a, **k: sent.append(a), True)
    with pytest.raises(PermissionError):
        guard(can.Message(arbitration_id=aid, data=data, is_extended_id=False))
    assert not sent and not guard.sent and len(guard.blocked) == 1


def test_passive_guard_blocks_even_firmware_query():
    guard = ro.ReadOnlySendGuard(lambda *a, **k: pytest.fail("must not transmit"))
    with pytest.raises(PermissionError):
        guard(can.Message(arbitration_id=0x4AF, data=b"\x01", is_extended_id=False))


@pytest.mark.parametrize("query", [False, True])
def test_real_sdk_probe_with_virtual_device(query):
    # Import the inspected official simulator. This backend is in-process and
    # never opens a physical SocketCAN interface.
    import sys
    sys.path.insert(0, str(ROOT / "pyAgxArm"))
    from tests.slaves.nero_can_slave import NeroCanSlave
    channel = "readonly_" + uuid.uuid4().hex
    device = NeroCanSlave(channel)
    stop = threading.Event()
    device.start()

    def emit():
        while not stop.wait(0.03):
            device.emit_proactive_feedback_once()

    thread = threading.Thread(target=emit, daemon=True)
    thread.start()
    try:
        result = ro.probe(channel, duration=0.35, query_firmware=query, interface="virtual")
        assert result["feedback_verified"], result
        assert not result["blocked_frames"]
        assert len(result["joint_angles_rad"]) == 7
        assert result["joint_enabled_feedback"] == [False] * 7
        assert result["motion_or_enable_frames_sent"] == 0
        if query:
            assert result["firmware"]["software_version"] == "1.11"
            assert result["profile"] == "v111"
            assert result["transmitted_frames"] == [{"id":"0x4af","data":"01"}]
        else:
            assert result["transmitted_frames"] == []
        time.sleep(0.05)
        assert all(f.arbitration_id == 0x4AF and bytes(f.data) == b"\x01"
                   for f in device.host_frames)
    finally:
        stop.set()
        thread.join(timeout=1)
        device.stop()
