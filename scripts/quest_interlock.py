"""First-fault record shared by motion workers, the session and episode finalization."""
import json
import os
from pathlib import Path
import tempfile
import time


def read_interlock(session):
    try:
        return json.loads((session/'motion_inhibited.json').read_text())
    except FileNotFoundError:
        return None


def stop_file_signature(path):
    """Identify a retained STOP and detect a later operator action."""
    try:
        state = path.stat()
    except FileNotFoundError:
        return None
    return {key:getattr(state,key) for key in ('st_dev','st_ino','st_mtime_ns','st_ctime_ns','st_size')}


def latch_interlock(session, channel, reason, *, details=None):
    # Publish the complete record once. Two workers may observe the same stop.
    record = dict(channel=channel,reason=reason,t_ns=time.monotonic_ns())
    if details is not None:
        record['details'] = details
    with tempfile.NamedTemporaryFile(mode='w',dir=session,delete=False) as file:
        scratch=Path(file.name)
        json.dump(record,file)
    try:
        os.link(scratch,session/'motion_inhibited.json')
    except FileExistsError:
        pass
    finally:
        scratch.unlink()
    return read_interlock(session)
