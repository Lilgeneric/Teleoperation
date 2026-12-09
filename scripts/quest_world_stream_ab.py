#!/usr/bin/env python3
"""Replay recorded Quest frames through the real loopback service and both readers."""

import argparse
import asyncio
from contextlib import ExitStack
import hashlib
import json
from pathlib import Path
import secrets
import time

import numpy as np
from tornado.httpclient import HTTPRequest
from tornado.websocket import websocket_connect

from auto_research_teleop import sha256
from quest_episode import CHANNELS, document
from quest_timing_report import intervals_ms, percentiles
from quest_world import FrameHub, PORT, WorldReader, _serve_world_http, decode


BRIDGE_FIELDS = frozenset(('ack','websocket_received_ns','transport_ack_valid','connection_epoch',
                           'heading_epoch','heading_epoch_reason'))


def browser_content(frame):
    return {k:v for k,v in frame.items() if k not in BRIDGE_FIELDS}


def body_digest(frames):
    payload = json.dumps([browser_content(frame) for frame in frames],
                         separators=(',',':'),sort_keys=True,allow_nan=False)
    return hashlib.sha256(payload.encode()).hexdigest()


async def send_original_intervals(endpoint, frames, stop=None):
    port,token = endpoint.split('/')
    prefixes = [json.dumps(browser_content(row['frame']),separators=(',',':'),allow_nan=False)[:-1]
                for row in frames]
    request = HTTPRequest(f'ws://127.0.0.1:{port}/{token}/frame',
                          headers={'Origin':f'http://127.0.0.1:{PORT}'},connect_timeout=2.)
    ws = await websocket_connect(request)
    sent = []
    try:
        ack = await asyncio.wait_for(ws.read_message(),2.)
        start = time.monotonic_ns()+150_000_000
        origin = frames[0]['received_ns']
        for frame,prefix in zip(frames,prefixes):
            due = start+frame['received_ns']-origin
            if stop is None:
                await asyncio.sleep(max(0.,(due-time.monotonic_ns())/1e9))
            else:
                while (remaining:=(due-time.monotonic_ns())/1e9)>0. and not stop.is_set():
                    await asyncio.sleep(min(remaining,.05))
                if stop.is_set():
                    break
            if ack is None or not ack.isdecimal():
                raise RuntimeError('mock headset did not receive a transport challenge')
            payload = prefix+',"ack":"'+ack+'"}'
            sending = time.monotonic_ns()
            await ws.write_message(payload)
            sent.append(dict(source_sequence=frame['sequence'],due_ns=due,send_ns=sending,
                             send_end_ns=time.monotonic_ns()))
            ack = await asyncio.wait_for(ws.read_message(),2.)
    finally:
        ws.close()
    return sent


def collect(reader, rows):
    def record(sequence, received, frame, reader_ns):
        context = reader.frame_context()
        rows.append(dict(hub_sequence=sequence,received_ns=round(received*1e9),reader_ns=reader_ns,
                         websocket_received_ns=frame['websocket_received_ns'],raw_frame=frame,
                         context=context, hand={side:reader.frame_context(side) for side in ('l','r')}))
    reader.raw_packet_sink = record


def round_metrics(frames, received, send, digest):
    stats = {}
    for arm,rows in received.items():
        if (len(rows)!=len(frames) or [r['hub_sequence'] for r in rows]!=list(range(1,len(frames)+1))
                or body_digest(r['raw_frame'] for r in rows)!=digest
                or not all(r['raw_frame']['transport_ack_valid'] for r in rows)):
            raise ValueError(f'{arm}: the loopback reader did not receive the complete unmodified stream')
        ingress = np.array([r['websocket_received_ns'] for r in rows],dtype=np.int64)
        published = np.array([r['received_ns'] for r in rows],dtype=np.int64)
        arrival = np.array([r['reader_ns'] for r in rows],dtype=np.int64)
        gap = intervals_ms(arrival)
        stats[arm] = dict(frames=len(arrival), websocket_to_publish_ms=percentiles((published-ingress)/1e6),
                          publish_to_reader_ms=percentiles((arrival-published)/1e6),
                          websocket_to_reader_ms=percentiles((arrival-ingress)/1e6),
                          receive_interval_ms=percentiles(gap), reader_gaps_over_40ms=int(np.count_nonzero(gap>40)))
    left,right = (received[arm] for arm in CHANNELS)
    skew = [abs(a['reader_ns']-b['reader_ns'])/1e6 for a,b in zip(left,right)]
    wire = [r['send_ns'] for r in send]
    return dict(arms=stats,reader_skew_ms=percentiles(skew),sender_interval_ms=percentiles(intervals_ms(wire)),
                source_interval_ms=percentiles(intervals_ms(row['received_ns'] for row in frames)),
                sender_lateness_ms=percentiles((row['send_ns']-row['due_ns'])/1e6 for row in send))


def replay(frames, threaded, folder):
    token = secrets.token_urlsafe(16)
    received = {arm:[] for arm in CHANNELS}
    hub = FrameHub()
    with _serve_world_http(hub,token,threaded_stream=threaded) as port, ExitStack() as clients:
        endpoint = f'{port}/{token}'
        for arm in CHANNELS:
            reader = WorldReader(endpoint,recover_transport=True)
            collect(reader,received[arm])
            clients.callback(reader.stop)
            reader.run()
        with hub.condition:
            if not hub.condition.wait_for(lambda:hub.stream_subscribers==len(CHANNELS),timeout=5.):
                raise RuntimeError('both local WorldReaders must subscribe before replay')
        sent = asyncio.run(send_original_intervals(endpoint,frames))
        deadline = time.monotonic()+1.
        while min(map(len,received.values()))<len(frames) and time.monotonic()<deadline:
            time.sleep(.005)
    folder.mkdir()
    for arm,rows in received.items():
        with (folder/f'{arm}.jsonl').open('x') as stream:
            for live in rows:
                source_sequence = frames[live['hub_sequence']-1]['sequence']
                stream.write(json.dumps(dict(source_sequence=source_sequence,**live),
                                        separators=(',',':'),allow_nan=False)+'\n')
    document(folder/'sent.json',sent)
    digest = body_digest(r['frame'] for r in frames)
    return dict(digest=digest,**round_metrics(frames,received,sent,digest))


def main():
    from quest_raw_preview import capture_frames

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture',type=Path)
    parser.add_argument('--window',action='append',required=True,help='inclusive source sequence range START:END')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--pairs',type=int,default=2)
    args = parser.parse_args()
    if args.pairs<1:
        parser.error('at least one comparison pair is required')
    frames = capture_frames(args.capture)
    selections = []
    for window in args.window:
        first,last = (int(value) for value in window.split(':'))
        selection = [row for row in frames if first<=row['sequence']<=last]
        if (first>=last or [r['sequence'] for r in selection]!=list(range(first,last+1))
                or any(d<=0 for d in np.diff([r['received_ns'] for r in selection]))):
            parser.error(f'{window} requires contiguous Quest frames and increasing arrival times')
        for row in selection:
            decode(row['frame'])
        selections.append((window,selection))
    args.output.mkdir(parents=True,exist_ok=False)
    metadata = args.capture/'smoothness_capture.json'
    raw_path = args.capture/json.loads(metadata.read_text())['quest_frames']
    report = dict(input=str(raw_path.resolve()),input_sha256=sha256(raw_path),rounds=[],completed=False,
                  method='Actual Quest WebSocket and NDJSON handlers, two WorldReader sockets, original '
                         'arrival intervals with a new local challenge. No ADB or robot CAN connection.')
    try:
        for window,selection in selections:
            for pair in range(args.pairs):
                for threaded in ((True,False) if pair%2==0 else (False,True)):
                    mode = 'threaded' if threaded else 'event-loop'
                    folder = args.output/f'{window.replace(":","-")}_{pair+1:02d}_{mode}'
                    print(f'{window} {pair+1} {mode}',flush=True)
                    metrics = replay(selection,threaded,folder)
                    report['rounds'].append(dict(window=window,pair=pair+1,mode=mode,folder=folder.name,**metrics))
                    document(args.output/'result.json',report)
        report['completed'] = True
    finally:
        document(args.output/'result.json',report)


if __name__=='__main__':
    main()
