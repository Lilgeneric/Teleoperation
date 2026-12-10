"""Check paired deadline and feedback semantics without any CAN connection."""

from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))

from quest_bimanual_preview import ARMS, EncoderSample, PairRejected, plan_inputs, run_clock
import quest_bimanual_return_retime as return_retime


class Clock:
    def __init__(self):
        self.ns = 1_000_000_000

    def now(self):
        return self.ns

    def wait(self, seconds):
        self.ns += round(seconds*1e9)


class Corridor:
    def __init__(self, prepare):
        self.prepare = prepare
        self.start = np.zeros(7)
        self.initial = self.check(self.start,measured=True)

    def check(self, q, *, measured=False):
        return SimpleNamespace(translation=np.zeros(3))

    def step(self, before, after, period):
        self.prepare()


def test_full_route_plan_requires_explicit_passive_admission():
    plan = dict(analysis_only=True,zero_motion_only=True,translation_gain=1.,control_period_s=.02)
    with pytest.raises(PairRejected,match='limited to passive preview'):
        plan_inputs(plan)


@pytest.mark.parametrize('failure',[None,'stale','stop','deadline','moved','timestamp'])
def test_pair_is_audited_only_when_both_models_and_latest_feedback_pass(failure):
    clock = Clock()
    stopped = False
    changed = False
    audit_rows = []
    routes = {arm:np.zeros((3,7)) for arm in ARMS}
    routes['can1'][1,0] = .001
    routes['can0'][1,0] = -.001

    def prepare_right():
        nonlocal changed,stopped
        changed = True
        if failure=='stop':
            stopped = True
        if failure=='deadline':
            clock.wait(.04)

    def observe_right():
        if changed and failure=='stale':
            raise PairRejected('right encoder feedback stale','can0')
        q = np.zeros(7)
        if changed and failure=='moved':
            q[2] = .02
        stamp = clock.now()-100_000_000 if changed and failure=='timestamp' else clock.now()
        return EncoderSample(q,stamp,clock.now())

    corridors = {'can1':Corridor(lambda:None),'can0':Corridor(prepare_right)}
    readers = {'can1':lambda:EncoderSample(np.zeros(7),clock.now(),clock.now()),'can0':observe_right}

    def run():
        return run_clock(routes,2,corridors,readers,lambda:stopped,
                         lambda event,**fields:audit_rows.append((event,fields)),clock=clock.now,wait=clock.wait)

    if failure:
        reason = {'stale':'stale','stop':'stopped','deadline':'deadline','moved':'differs from planned HOLD',
                  'timestamp':'timestamp regressed'}[failure]
        with pytest.raises(PairRejected,match=reason):
            run()
        assert [(event,fields.get('tick')) for event,fields in audit_rows]==[
            ('paired_hold_before',None),('paired_waypoint',0)]
        return

    result = run()
    assert result['shared_ticks']==3
    assert result['due_to_pair_ready_ms']['max']==0.
    assert result['paired_ready_interval_ms']['p95']==20.
    assert result['stationary_hold_verified_before_after']
    rows = [fields for event,fields in audit_rows if event=='paired_waypoint']
    assert [r['phase'] for r in rows]==['outbound','outbound','return']
    assert [rows[1]['arms'][arm]['target_q_rad'][0] for arm in ARMS]==[.001,-.001]


def test_compact_return_stops_trimming_as_soon_as_either_arm_moves(monkeypatch, tmp_path):
    source = tmp_path/'original.json'
    source.write_text('{}')
    forward = 5
    routes = {arm: np.zeros((20, 7)) for arm in ARMS}
    routes['can1'][1:15, 0] = .01
    routes['can0'][1:17, 0] = -.01
    monkeypatch.setattr(return_retime, 'plan_inputs', lambda *_args, **_kw:
                        (None, None, None, None, None, forward, routes))
    seen = {}

    def validate(_sources, _limits, compact, _mounts, _certified, _stop):
        seen.update(compact)
        return None, None, 60.

    monkeypatch.setattr(return_retime, 'preflight', validate)
    plan = dict(control_period_s=.02, dwell_ticks=2, source_phase_s=[0., .02, .04])
    result = return_retime.compact(plan, source, .12)
    assert result['source_phase_s'] == plan['source_phase_s']
    assert result['dwell_ticks'] == plan['dwell_ticks']
    assert result['return_timing_comparison']['omitted_identical_paired_ticks'] == 4
    for arm in ARMS:
        np.testing.assert_array_equal(seen[arm][:11], routes[arm][:11])
        np.testing.assert_array_equal(seen[arm][11:], routes[arm][15:])
        np.testing.assert_array_equal(result['return_rad'][arm], seen[arm][forward-1:])


def test_independent_return_advances_only_redundant_hold_targets(monkeypatch, tmp_path):
    source = tmp_path/'original.json'
    source.write_text('{}')
    forward = 5
    routes = {arm:np.zeros((20,7)) for arm in ARMS}
    routes['can1'][1:7,0] = .01
    routes['can1'][7:10,0] = [.008,.006,.002]
    routes['can0'][1:15,0] = -.01
    routes['can0'][15:18,0] = [-.009,-.006,-.003]
    monkeypatch.setattr(return_retime,'plan_inputs',lambda *_args,**_kw:
                        (None,None,None,None,None,forward,routes))

    def validate(_sources,_limits,compact,_mounts,certified,_stop,*,full_route_analysis):
        assert certified and full_route_analysis
        np.testing.assert_array_equal(compact['can1'],routes['can1'])
        np.testing.assert_array_equal(compact['can0'][:forward],routes['can0'][:forward])
        return None,None,60.

    monkeypatch.setattr(return_retime,'preflight',validate)
    plan = dict(analysis_only=True,zero_motion_only=True,control_period_s=.02,dwell_ticks=2)
    result = return_retime.compact_independent(plan,source,.12)
    right = np.asarray(result['return_rad']['can0'])
    timing = result['return_timing_comparison']['arms']['can0']
    assert timing['omitted_identical_ticks'] == 4
    assert timing['extra_origin_hold_ticks'] == 4
    np.testing.assert_array_equal(right[:-4],routes['can0'][forward-1+4:])
    assert np.all(right[-4:] == routes['can0'][-1])


def test_independent_return_preserves_intermediate_stationary_dwell(monkeypatch,tmp_path):
    source = tmp_path/'original.json'
    source.write_text('{}')
    forward = 5
    routes = {arm:np.zeros((50,7)) for arm in ARMS}
    for route in routes.values():
        route[1:7,0] = .01
        route[7:40,0] = .008
        route[40:43,0] = [.006,.004,.002]
    monkeypatch.setattr(return_retime,'plan_inputs',lambda *_args,**_kw:
                        (None,None,None,None,None,forward,routes))
    monkeypatch.setattr(return_retime,'preflight',lambda *_args,**_kw:(None,None,60.))
    plan = dict(analysis_only=True,zero_motion_only=True,control_period_s=.02,dwell_ticks=2)
    result = return_retime.compact_independent(plan,source,.12,trim_intermediate=True)
    for arm in ARMS:
        positions = np.asarray(result['return_rad'][arm])[:,0]
        assert np.count_nonzero(positions == .008) == 16
        assert result['return_timing_comparison']['arms'][arm]['omitted_intermediate_hold_ticks'] == 17
        np.testing.assert_array_equal(positions[-10:],routes[arm][-10:,0])


def test_local_pacing_resampling_keeps_both_arms_on_one_progress_clock():
    from quest_bimanual_pacing import resample_leg

    joints = np.zeros((30,7))
    joints[:,0] = np.linspace(0.,.29,30)
    demand = np.full(29,.007)
    paths = {'can1':joints,'can0':-joints}
    demand[14] = .02
    slowed,phase = resample_leg(paths,demand,.014)
    assert len(phase)>len(joints) and np.all(np.diff(phase)>0.)
    assert phase[0]==0. and phase[-1]==len(joints)-1
    for arm,q in paths.items():
        np.testing.assert_array_equal(slowed[arm][[0,-1]],q[[0,-1]])
    np.testing.assert_array_equal(slowed['can1'],-slowed['can0'])
