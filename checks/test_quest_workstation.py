import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from quest_dashboard import ArmLog,Workstation
from quest_session import read_action


def test_recording_accepts_only_fresh_camera_data_after_a_gap():
    from quest_camera_feed import recording_frame
    source=SimpleNamespace(process=SimpleNamespace(poll=lambda:None),timed=[])
    clock=lambda:10.
    assert recording_frame(source,clock) is None
    source.timed.append((12,8_000_000_000,b'old'))
    assert recording_frame(source,clock) is None
    source.timed.append((13,9_980_000_000,b'new'))
    assert recording_frame(source,clock)==source.timed[-1]
    source.process.poll=lambda:1
    assert recording_frame(source,clock) is None


def test_workstation_refuses_live_start_without_site_confirmation():
    app=Workstation({},8765)
    with pytest.raises(ValueError,match='净空'):
        app.action('start',dict(mode='live',rotation=True,site_clear=False))
    assert app.worker is None


def test_stale_client_cannot_stop_another_session():
    replies=[]
    sock=SimpleNamespace(recvfrom=lambda _: (b'stop@previous','ui'),sendto=lambda *args:replies.append(args))
    assert read_action(sock,run_id='current')==(b'',None)
    assert replies==[(b'error: session changed','ui')]


def test_telemetry_reader_keeps_partial_lines_and_does_not_repeat_events(tmp_path):
    path=tmp_path/'events.jsonl'
    target=json.dumps(dict(event='proposed_target',host_monotonic_ns=123,tcp=[[1,0,0,.1],[0,1,0,.2],[0,0,1,.3]]))
    path.write_text(target[:23])
    log=ArmLog()
    assert log.refresh(path)=={}
    with path.open('a') as out:out.write(target[23:]+'\n')
    assert log.refresh(path)==dict(target_ns=123,target=[100.,200.,300.],proposed=True)
    offset=log.offset
    assert log.refresh(path)['proposed'] and log.offset==offset
