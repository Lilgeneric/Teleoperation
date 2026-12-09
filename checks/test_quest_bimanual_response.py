"""Check virtual paired release, feedback age, and endpoint timing."""

from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))

from nero_research_round import Corridor, Limits
from pyAgxArm import NeroFW
from quest_bimanual_response import CHANNELS, PERIOD_NS, build_timing, simulate
from quest_bimanual_sdk_trial import expected_fault, trial


class Model:
    def __init__(self, speed):
        self.joint_speed = np.full(7,speed)
        self.linear_speed = .05
        self.pin = SimpleNamespace(log3=lambda _:np.zeros(3))

    def validate(self, q, *, measured=False):
        return q

    def pose(self, q):
        return SimpleNamespace(translation=np.asarray(q)[:3]/10.,rotation=np.eye(3))


def clocks(count):
    rows = []
    for i in range(count):
        due = (i+1)*PERIOD_NS
        # Alternate readiness delay while preserving a 20 ms target clock.
        ready = due+(2 if i%2 else 8)*1_000_000
        arms = {arm:dict(read_ns=ready,measured_ns=due-2_000_000) for arm in CHANNELS}
        rows.append(dict(due_ns=due,ready_ns=ready,arms=arms))
    return build_timing(rows)

@pytest.mark.parametrize('fault_tick',[6,35])
def test_virtual_first_gate_deadline_stops_before_any_sdk_group(tmp_path,fault_tick):
    excursion = np.r_[np.linspace(0.,.009,12),np.repeat(.009,20),np.linspace(.009,0.,16)]
    routes = {arm:np.column_stack((excursion,np.zeros((len(excursion),6)))) for arm in CHANNELS}
    limits = Limits(25.,8.,6.,50.,20.,10)
    corridors = {arm:Corridor(Model(3.),q[0],limits) for arm,q in routes.items()}
    firmware = dict.fromkeys(CHANNELS,NeroFW.V121)
    fit = dict(models={arm:dict(delay_s=[.01]*7,tau_s=[.015]*7) for arm in CHANNELS},
               sdk_duration_ms={arm:dict(p95=1.,p99=2.) for arm in CHANNELS})
    result = trial(routes,corridors,firmware,32,20,np.full(len(excursion),1_000_000),fit,0.,
                   'late-first-gate',tmp_path/'gate',fault_tick=fault_tick,per_arm_release=True)
    assert expected_fault(result,'late-first-gate',fault_tick)
    assert all(counts['target']==4*fault_tick and counts['hold']==4
               for counts in result['virtual_sdk_frames'].values())


@pytest.mark.parametrize(('sdk_ms','right_speed','expected_failure'),[
    (1.,3.,None), (22.,3.,'deadline'), (1.,.08,'lead'),
])
def test_virtual_release_checks_both_arms_before_advancing(sdk_ms,right_speed,expected_failure):
    forward,dwell,count = 28,24,40
    routes = {arm:np.zeros((count,7)) for arm in CHANNELS}
    excursion = np.r_[0.,.0015,.003,.0045,np.repeat(.0045,dwell),np.linspace(.0045,0.,count-forward)]
    for q in routes.values():
        q[:,0] = excursion
    limits = Limits(25.,8.,6.,50.,20.,10)
    corridors = {arm:Corridor(Model(right_speed if arm=='can0' else 3.),q[0],limits)
                 for arm,q in routes.items()}
    timing = clocks(count)
    fit = {arm:dict(delay_s=[.075]*7,tau_s=[.015]*7) for arm in CHANNELS}
    durations = dict.fromkeys(CHANNELS,sdk_ms)
    outcome = simulate(routes,forward,dwell,timing,corridors,fit,durations,0.,0.,with_tracking=False)
    if expected_failure:
        assert not outcome['complete']
        assert expected_failure in outcome['rejection']['reason']
        assert outcome['accepted_pairs']==outcome['rejection']['tick']
        assert outcome['return_check'] is None
        if expected_failure=='lead':
            assert outcome['rejection']['arm']=='can0'
        return

    assert outcome['complete'] and outcome['return_check']['verified']
    assert outcome['endpoint_shared_stable_ms']>=300.
    paced = simulate(routes,forward,dwell,timing,corridors,fit,durations,10.,0.,with_tracking=False)
    assert paced['complete']
    assert paced['modeled_completion_intervals_ms']['p95']==20.
    assert outcome['modeled_completion_intervals_ms']['p95']==26.
    assert paced['modeled_pair_completion_delay_ms']['p50']>outcome['modeled_pair_completion_delay_ms']['p50']


def test_virtual_clock_cannot_use_future_encoder_sample():
    rows = [dict(due_ns=i*PERIOD_NS,ready_ns=i*PERIOD_NS+1,
                 arms={arm:dict(read_ns=i*PERIOD_NS,measured_ns=i*PERIOD_NS+1) for arm in CHANNELS}) for i in range(2)]
    with pytest.raises(ValueError,match='encoder availability'):
        build_timing(rows)
