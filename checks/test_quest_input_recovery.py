import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
import quest_record_buttons
import quest_world


def read_frames(monkeypatch, samples):
    matrix = np.eye(4).ravel().tolist()

    class Response(list):
        status = 200

    rows = Response()
    for seq, host, xr, changes in samples:
        hand = dict(matrix=matrix, primary=True, secondary=False, trigger=0., grip=0.)
        frame = dict(frame=seq, device_ms=xr*1000, generation=1, space='local-floor', visible=True,
                     head=matrix, hands={'left':hand.copy(), 'right':hand.copy()},
                     room_id='a'*32, room_revision=1, heading_epoch='b'*32)
        primary = changes.get('primary', True)
        if primary is None:
            del frame['hands']['left']
        else:
            frame['hands']['left']['primary'] = primary
            frame['hands']['left']['secondary'] = changes.get('stop', False)
        frame.update({k:v for k,v in changes.items() if k not in ('primary', 'stop')})
        rows.append(json.dumps([seq, host, frame]).encode()+b'\n')

    sock = SimpleNamespace(settimeout=lambda *_: None, setsockopt=lambda *_: None)
    conn = SimpleNamespace(sock=sock, request=lambda *_: None, getresponse=lambda:rows, close=lambda:None)
    monkeypatch.setattr(quest_world.http.client, 'HTTPConnection', lambda *_a, **_kw: conn)
    reader = quest_world.WorldReader('123/test', recover_transport=True)
    packets = []
    reader.packet_sink = lambda *_: packets.append((reader.control_packet('l', transport=True),
                                                    reader.frame_context('l')))
    reader.running = True
    reader._read()
    assert reader.error is None
    return packets


def test_transport_batch_must_drain_before_resume(monkeypatch):
    samples = [(1, 1., 5., {}), (2, 1.14, 5.011, {}), (3, 1.151, 5.022, {}), (4, 1.162, 5.033, {})]
    samples.extend((5+i, 1.163+.001*i, 5.044+.011*i, {}) for i in range(12))
    samples.extend([(17,1.185,5.176,{}),(18,1.196,5.187,{})])
    packets = read_frames(monkeypatch, samples)
    assert all(p[4:6] == (1,0) for p,_ in packets)
    assert [p[-1][1] for p,_ in packets] == [False]+[True]*16+[False]
    assert packets[-1][0][-1] == (1.14, False)


@pytest.mark.parametrize('host,xr,changes,reason', [
    (1.31, 5.011, {}, 'input_host_gap'),
    (1.14, 5.14, {}, 'input_host_and_source_gap'),
    (1.14, 5.011, {'frame':3}, 'input_sequence_gap'),
    (1.14, 5.011, {'room_revision':2}, 'reference_space_changed'),
    (1.14, 5.011, {'heading_epoch':None}, 'reference_space_changed'),
    (1.14, 5.011, {'visible':False}, 'input_host_gap'),
])
def test_transport_cannot_recover_a_discontinuity(monkeypatch, host, xr, changes, reason):
    last, context = read_frames(monkeypatch, [(1,1.,5.,{}),(2,host,xr,changes)])[-1]
    assert last[4:6] == (2,1)
    assert last[-1] == (0., False)
    assert context['last_input_change'] == reason


@pytest.mark.parametrize('changes,reason', [({'primary':False},'start_button_released'),
                                           ({'primary':None},'controller_pose_lost'),
                                           ({'stop':True},'stop_button_pressed')])
def test_hand_epoch_changes_even_during_transport_recovery(monkeypatch, changes, reason):
    last, context = read_frames(monkeypatch, [(1,1.,5.,{}),(2,1.14,5.011,{}),(3,1.141,5.022,changes)])[-1]
    assert last[4:6] == (1,1)
    assert last[-1] == (1.14, True)
    assert context['last_hand_change'] == reason


def test_transport_recovery_expires_when_backlog_remains(monkeypatch):
    samples = [(1,1.,5.,{}),(2,1.14,5.011,{})]
    samples.extend((3+i,1.151+.011*i,5.022+.011*i,{}) for i in range(28))
    last, context = read_frames(monkeypatch, samples)[-1]
    assert last[4:6] == (2,1)
    assert last[-1] == (0., False)
    assert context['last_input_change'] == 'input_transport_recovery_expired'


@pytest.fixture
def episode_buttons(monkeypatch):
    clock = SimpleNamespace(host=10., xr=5., generation=1)
    monkeypatch.setattr(quest_record_buttons, 'time', SimpleNamespace(monotonic=lambda:clock.host))
    reader = SimpleNamespace(packet=lambda:(clock.generation,),
                             frame_context=lambda:{'quest_sample_s':clock.xr})
    controls = quest_record_buttons.EpisodeButtons(reader)

    def feed(left=0., right=0., *, count=1, hands=('head','l','r'), xr_dt=.05, **keys):
        for _ in range(count):
            clock.host += .05
            clock.xr += xr_dt
            controls.sample(0, clock.host, dict.fromkeys(hands), dict(leftGrip=(left,), rightGrip=(right,), **keys))
    return controls, clock, feed


@pytest.mark.parametrize('grips,action', [((1.,0.),'next'),((0.,1.),'redo')])
def test_quest_shortcut_fires_once_per_grip(episode_buttons, grips, action):
    controls, clock, feed = episode_buttons
    feed(count=2)
    feed(*grips, count=13)
    assert controls.pending(0) is None
    feed(*grips, count=4)
    assert controls.pending(0) == action
    feed(*grips, count=20)
    assert controls.pending(0) is None
    feed()
    feed(*grips, count=17)
    assert controls.pending(0) == action


@pytest.mark.parametrize('interrupt', ['grips','A','Y','tracking','generation'])
def test_quest_shortcut_requires_releasing_after_interruption(episode_buttons, interrupt):
    controls, clock, feed = episode_buttons
    feed(count=2)
    feed(1., count=6)
    if interrupt=='grips':feed(1.,1.)
    elif interrupt=='tracking':feed(1.,hands=('head','l'))
    elif interrupt=='generation':
        clock.generation += 1
        feed(1.)
    else:feed(1., **{interrupt:True})
    feed(1., count=22)
    assert controls.pending(0) is None
    feed()
    feed(1., count=17)
    assert controls.pending(0) == 'next'


def test_quest_gesture_does_not_outlive_its_episode_or_xr_clock(episode_buttons):
    controls, clock, feed = episode_buttons
    feed(count=2)
    feed(1., count=17, xr_dt=.01)
    assert controls.pending(0) is None
    feed()
    feed(1., count=5)
    episode_started = round(clock.host*1e9)
    feed(1., count=12)
    assert controls.pending(episode_started) is None
