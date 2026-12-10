"""Synthetic frame clocks and virtual CAN only; no physical actuation."""
import importlib.util
from pathlib import Path
import sys
import time

import can
import pytest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from nero_feedback import FeedbackGate,FollowClutch,REQUIRED_IDS,STATUS_ID,JOINT_IDS


class Clock:
    def __init__(self):self.t=10.;self.offset=1000.
    def mono(self):return self.t
    def wall(self):return self.t+self.offset


def fill(gate,clock,skip=(),lag=0.):
    for aid in REQUIRED_IDS:
        if aid not in skip:
            gate.observe(can.Message(arbitration_id=aid,data=bytes(8),is_extended_id=False,
                                     timestamp=clock.wall()-lag))


def setup_gate():
    clock=Clock();gate=FeedbackGate(clock.mono,clock.wall);fill(gate,clock)
    return gate,clock


def test_normal_complete_feedback_allows_targets():
    gate,clock=setup_gate()
    assert gate.poll().kind=='ready'
    clock.t+=.01
    assert gate.snapshot().fresh


def test_status200ms_stops_targets_without_disabling_or_requiring_larger_timeout():
    gate,clock=setup_gate();clock.t+=.201;fill(gate,clock,skip=(STATUS_ID,))
    state=gate.poll()
    assert state.kind=='paused' and not state.allow_targets
    assert not state.snapshot.hard_failure
    assert '0x2a1' in state.snapshot.reason


def test_recovery_requires_stability_and_new_release_while_A_remains_held():
    gate,clock=setup_gate();clutch=FollowClutch()
    assert not clutch.sample(False,False,True)
    assert clutch.sample(True,False,True)
    clock.t+=.201;fill(gate,clock,skip=(STATUS_ID,))
    state=gate.poll();clutch.apply_feedback(state)
    assert not state.allow_targets and not clutch.sample(True,False,False)
    clock.t+=.01;fill(gate,clock)
    assert gate.poll().kind=='recovering'
    clock.t+=.15;fill(gate,clock)
    assert gate.poll().kind=='recovering'
    clock.t+=.06;fill(gate,clock)
    state=gate.poll();assert state.kind=='recovered'
    clutch.apply_feedback(state)
    assert not clutch.sample(True,False,True)  # held A cannot auto-resume
    assert not clutch.sample(False,False,True)
    assert clutch.sample(True,False,True)


def test_actual500ms_loss_latches_even_if_frames_later_return():
    gate,clock=setup_gate();clock.t+=.501;fill(gate,clock,skip=(STATUS_ID,))
    assert gate.poll().kind=='fault'
    fill(gate,clock)
    assert gate.poll().kind=='fault'


def test_one_old_joint_group_is_not_hidden_by_fresh_joint7_timestamp():
    gate,clock=setup_gate();clock.t+=.16;fill(gate,clock,skip=(JOINT_IDS[0],))
    assert gate.poll().kind=='paused'


def test_joint_group_coherence_blocks_mixed_time_joint_vector():
    gate,clock=setup_gate();clock.t+=.06;fill(gate,clock,skip=(JOINT_IDS[0],))
    state=gate.poll()
    assert state.kind=='paused' and 'spread' in state.snapshot.reason


def test_arriving_backlogged_frames_are_not_considered_fresh():
    gate,clock=setup_gate();clock.t+=.02;fill(gate,clock,lag=.25)
    state=gate.poll()
    assert state.kind=='paused' and not state.allow_targets
    assert state.snapshot.ages_s['0x2a1']==pytest.approx(.25)


def test_wall_clock_step_after_receive_does_not_create_false_timeout():
    gate,clock=setup_gate();clock.offset+=30;clock.t+=.01
    assert gate.snapshot().fresh


def test_missing_initial_frames_do_not_latch_startup_snapshot():
    clock=Clock();gate=FeedbackGate(clock.mono,clock.wall)
    assert not gate.snapshot().fresh
    fill(gate,clock)
    assert gate.poll().kind=='ready'


@pytest.mark.parametrize('timestamp',[0.,float('nan'),float('inf'),1010.1])
def test_invalid_or_future_kernel_timestamp_never_authorizes_motion(timestamp):
    gate,clock=setup_gate()
    gate.observe(can.Message(arbitration_id=STATUS_ID,data=bytes(8),is_extended_id=False,timestamp=timestamp))
    assert not gate.poll().allow_targets


def test_invalid_timestamp_detail_marks_a_received_frame_and_clears_on_next_valid_frame():
    gate,clock = setup_gate()
    aid = 0x263
    invalid = clock.wall()+.010
    gate.observe(can.Message(arbitration_id=aid,data=bytes(8),is_extended_id=False,timestamp=invalid))
    snapshot = gate.snapshot()
    assert snapshot.hard_failure and snapshot.ages_s[hex(aid)] is None
    detail = snapshot.invalid_timestamps[hex(aid)]
    assert detail['kernel_timestamp_s']==pytest.approx(invalid)
    assert detail['wall_minus_kernel_s']==pytest.approx(-.010)
    gate.observe(can.Message(arbitration_id=aid,data=bytes(8),is_extended_id=False,timestamp=clock.wall()))
    assert gate.snapshot().fresh and not gate.snapshot().invalid_timestamps


def test_stop_button_requires_release_before_restart():
    clutch=FollowClutch();clutch.sample(False,False,True)
    assert clutch.sample(True,False,True)
    assert not clutch.sample(True,True,True)
    assert not clutch.sample(True,False,True)
    clutch.sample(False,False,True)
    assert clutch.sample(True,False,True)


def test_receive_filter_and_observer_are_socket_local_and_send_no_commands():
    from nero_readonly import connect_guarded
    from pyAgxArm import NeroFW
    seen=[];channel='virtual_feedback_filter_regression'
    arm,guard=connect_guarded(channel,NeroFW.V121,False,interface='virtual',
                              rx_ids=(STATUS_ID,),receive_observer=lambda f:seen.append(f.arbitration_id))
    sender=can.interface.Bus(interface='virtual',channel=channel)
    try:
        sender.send(can.Message(arbitration_id=0x251,data=bytes(8),is_extended_id=False))
        sender.send(can.Message(arbitration_id=STATUS_ID,data=bytes(8),is_extended_id=False))
        deadline=time.monotonic()+.5
        while not seen and time.monotonic()<deadline:time.sleep(.005)
        assert seen==[STATUS_ID]
        assert arm.get_arm_status() is not None
        assert not guard.sent and not guard.blocked
    finally:sender.shutdown();arm.disconnect()


def test_cached_feedback_time_survives_wall_step_and_expires_on_suspend():
    c=Clock()
    boot=[c.t]
    gate=FeedbackGate(c.mono,c.wall,elapsed=lambda:boot[0])
    kernel=c.wall()
    fill(gate,c)
    c.offset+=.47
    c.t+=.007
    boot[0]+=.007
    stamp,age=gate.sample_timing(STATUS_ID,kernel)
    assert stamp==pytest.approx(10.) and age==pytest.approx(.007)
    assert gate.snapshot().fresh
    boot[0]+=.55
    assert gate.sample_timing(STATUS_ID,kernel)[1]>.5
    assert gate.poll().kind=='fault'
