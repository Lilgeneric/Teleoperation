from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from io import BytesIO
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))

import quest_raw_preview
from quest_raw_preview import stream, windows


def frames():
    return [dict(sequence=i,received_ns=i*10_000_000,
                 frame=dict(visible=True,head=[1],hands={side:dict(primary=i in (2,3),secondary=False)
                                                        for side in ('left','right')}))
            for i in range(1,5)]


def test_loopback_world_replay_rejects_a_host_sequence_hole_before_starting():
    recorded = frames()
    del recorded[1]
    with ExitStack() as scope:
        with pytest.raises(ValueError,match='contiguous host sequences'):
            quest_raw_preview.stream_via_world(scope,recorded,('can1','can0'),False,None)


@pytest.mark.parametrize('corruption',[None,'missing','pose','clock'])
def test_zero_motion_capture_matches_original_payload_and_decoded_clock(tmp_path,corruption):
    source = [dict(sequence=30,frame=dict(device_ms=12.5,visible=True,head=[1],hands={}))]
    observation = dict(sequence=30,received_ns=500,reader_received_ns=600,
                       frame=dict(source[0]['frame'],ack='2',websocket_received_ns=400))
    decoded = {30:dict(received_ns=500,reader_received_ns=600,quest_sample_s=.0125)}
    if corruption=='pose':
        observation['frame']['head'] = [2]
    if corruption=='clock':
        observation['reader_received_ns'] += 1
    capture = tmp_path/'quest_frames.jsonl'
    capture.write_text('' if corruption=='missing' else json.dumps(observation)+'\n')
    if corruption is not None:
        with pytest.raises(ValueError,match='frames|payload|clocks'):
            quest_raw_preview.verify_raw_capture(tmp_path,source,decoded,1)
    else:
        result = quest_raw_preview.verify_raw_capture(tmp_path,source,decoded,1)
        assert result['first_sequence']==result['last_sequence']==30
        assert result['frames']==1


def test_paired_stream_has_one_clock_for_both_worker_connections(monkeypatch):
    recorded = frames()
    handlers = []

    class Server:
        server_port = 12345

        def __init__(self, address, handler):
            handlers.append(handler)

        def serve_forever(self, **_):
            pass

        def shutdown(self):
            pass

        def server_close(self):
            pass

    monkeypatch.setattr(quest_raw_preview,'ThreadingHTTPServer',Server)

    def receive(endpoint):
        _,token = endpoint.split('/')
        handler = object.__new__(handlers[0])
        handler.path = f'/{token}/stream'
        handler.wfile = BytesIO()
        handler.send_response = lambda status: status==200 or pytest.fail(f'Unexpected HTTP status {status}')
        handler.send_header = lambda *_: None
        handler.end_headers = lambda: None
        handler.do_GET()
        return [json.loads(line) for line in handler.wfile.getvalue().splitlines()]

    trace = {'can1':[],'can0':[]}
    with ExitStack() as stack:
        endpoints = stream(stack,recorded,('can1','can0'),trace)
        with ThreadPoolExecutor(max_workers=2) as executor:
            left,right = executor.map(receive,endpoints.values())
    assert left==right
    assert [row[0] for row in left]==[r['sequence'] for r in recorded]
    assert left[-1][1]-left[0][1]==pytest.approx(.03)
    for events in trace.values():
        assert [(sequence,scheduled) for sequence,scheduled,_,_ in events]==[
            (row[0],round(row[1]*1e9)) for row in left]
        assert all(scheduled<=begin<=end for _,scheduled,begin,end in events)


def test_window_pauses_include_reanchoring_and_exclude_preroll(tmp_path, monkeypatch):
    (tmp_path/'manifest.json').write_text(json.dumps(dict(
        actions_applied_to_robot=False,preview_frames_sent=False,control_settings={})))
    stamps_ms = [0,100,120,175,185]
    source = {i:dict(received_ns=t*1_000_000) for i,t in enumerate(stamps_ms,1)}
    proposals = [dict(quest_sequence=i,host_monotonic_ns=t*1_000_000,anchor_sequence=anchor)
                 for i,t,anchor in [(1,3,0),(2,102,2),(3,122,2),(4,177,4)]]
    events = dict(follow_interrupted=[],waypoint_expired=[])
    monkeypatch.setattr(quest_raw_preview,'analyze',
                        lambda *_: ({},(None,source,proposals,None,events,None)))
    metrics,*_ = quest_raw_preview.measured_scope(tmp_path,2,5)
    assert metrics['window_covered']
    assert metrics['window_pauses_over_40_ms']==1
    assert metrics['window_proposal_intervals_ms']['max']==55.


def test_paired_window_requires_both_grips_throughout():
    recorded = frames()
    interval = {'press':2,'release':3}
    assert list(windows(recorded,[interval]))==[(interval,recorded)]
    recorded[2]['frame']['hands']['right']['primary'] = False
    with pytest.raises(ValueError,match='both grips active'):
        list(windows(recorded,[interval]))


def test_affinity_comparison_keeps_planning_inputs_and_requires_disjoint_available_cpus():
    masks = quest_raw_preview.worker_cpu_sets(['can1:6,4','can0:12,14'],set(range(20)))
    assert masks=={'can1':[4,6],'can0':[12,14]}
    baseline,treatment = quest_raw_preview.configurations('worker-affinity',('can1','can0'))
    assert (baseline[0],treatment[0])==('shared-cpus','separate-cpus')
    assert baseline[1:]==treatment[1:]
    with pytest.raises(ValueError,match='separate CPUs for both arms'):
        quest_raw_preview.worker_cpu_sets(['can1:4,6','can0:6,12'],set(range(20)))
    with pytest.raises(ValueError,match='available CPU numbers'):
        quest_raw_preview.worker_cpu_sets(['can1:4,6','can0:12,20'],set(range(20)))
