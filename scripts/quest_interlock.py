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


def latch_interlock(session, channel, reason):
    # Publish the complete record once. Two workers may observe the same stop.
    with tempfile.NamedTemporaryFile(mode='w',dir=session,delete=False) as file:
        scratch=Path(file.name)
        json.dump(dict(channel=channel,reason=reason,t_ns=time.monotonic_ns()),file)
    try:
        os.link(scratch,session/'motion_inhibited.json')
    except FileExistsError:
        pass
    finally:
        scratch.unlink()
    return read_interlock(session)
