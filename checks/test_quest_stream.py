"""Live-input transport regression fixtures; no ADB, robot or network access."""
import io
from pathlib import Path
import sys
import threading
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'QuestArmTeleop/src/oculus_reader/scripts'))
from oculus_reader import OculusReader, quest_app_is_resumed

POSE = 'r:' + ' '.join(map(str,np.eye(4).reshape(-1))) + '&R,A,rightTrig 0.7'


def reader():
    r = OculusReader.__new__(OculusReader)
    r.running = True
    r.tag = 'wE9ryARX'
    r._lock = threading.Lock()
    r._stop_event = threading.Event()
    r._packet_sequence = r._raw_packet_count = r._invalid_packet_count = 0
    r._stream_restarts = 0
    r._last_packet_monotonic = 0.
    r._stream_error = None
    r._logcat_connection = None
    r.last_transforms = {}; r.last_buttons = {}; r.print_FPS = False
    return r


@pytest.mark.parametrize('prefix', [
    '11-10 04:15:16.000 11151 11161 I wE9ryARX: ',
    '11-10 04:15:16.000 11151 11161 I wE9ryARX  : ',
    'I/wE9ryARX(11151): ',
])
def test_real_logcat_variants_preserve_pose_and_analogue_trigger(prefix):
    r = reader()
    transforms, buttons = r.process_data(r.extract_data(prefix + POSE))
    assert np.array_equal(transforms['r'], np.eye(4))
    assert buttons['A']
    assert buttons['rightTrig'] == (.7,)


def test_android_state_after_more_than_28_config_lines_is_detected():
    text = ('* Hist #0: ActivityRecord{target}\n'
            'mActivityComponent=com.rail.oculus.teleop/.MainActivity\n'
            + 'configuration=...\n'*40 + 'state=RESUMED\n')
    assert quest_app_is_resumed(text)
    assert not quest_app_is_resumed(text.replace('state=RESUMED','state=STOPPED'))


def test_another_activity_resumed_does_not_make_stopped_target_active():
    text = ('* Hist #0: target\nmActivityComponent=com.rail.oculus.teleop/.MainActivity\nstate=STOPPED\n'
            '* Hist #1: system\nmActivityComponent=com.oculus.guardian/.Main\nstate=RESUMED\n')
    assert not quest_app_is_resumed(text)


class Connection:
    def __init__(self, text):
        self.closed = False
        self.socket = SimpleNamespace(makefile=lambda:io.StringIO(text), shutdown=lambda _:None)
    def close(self): self.closed = True


def test_empty_or_corrupt_native_frames_never_make_data_fresh():
    r = reader()
    connection = Connection('I wE9ryARX: &R,A\nI wE9ryARX: r:nan&A\n')
    r.read_logcat_by_line(connection)
    assert connection.closed
    assert r.get_packet_sequence() == 0
    assert r.get_data_age() == float('inf')
    assert r._raw_packet_count == r._invalid_packet_count == 2


def test_valid_packet_updates_both_pose_and_buttons_atomically():
    r = reader(); r.read_logcat_by_line(Connection('I wE9ryARX: '+POSE+'\n'))
    transforms, buttons = r.get_transformations_and_buttons()
    assert r.get_packet_sequence() == 1
    assert r.get_data_age() < 1
    assert 'r' in transforms and buttons['A']


def test_eof_and_transport_error_reconnect_without_reusing_old_input():
    r = reader(); attempts = []
    r._stop_event = SimpleNamespace(wait=lambda _:None,set=lambda:None)
    def shell(command, callback):
        attempts.append(command)
        if len(attempts)==1: raise OSError('Wi-Fi interrupted')
        if len(attempts)==2: return
        callback(Connection('I wE9ryARX: '+POSE+'\n'))
        r.running = False
    r.device = SimpleNamespace(shell=shell)
    r._stream_loop()
    assert len(attempts) == 3
    assert all('logcat -T 1' in c for c in attempts)
    assert r._stream_restarts == 2
    assert r.get_packet_sequence() == 1
    assert r._stream_error is None
