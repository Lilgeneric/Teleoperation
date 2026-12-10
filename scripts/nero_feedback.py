"""Receive-only freshness gate. A short gap blocks targets; recovery needs a new clutch."""
from collections import deque
from dataclasses import dataclass, field
import math
import threading
import time

STATUS_ID = 0x2A1
JOINT_IDS = (0x2A5, 0x2A6, 0x2A7, 0x2A9)
DRIVER_IDS = tuple(range(0x261, 0x268))
REQUIRED_IDS = (STATUS_ID,) + JOINT_IDS + DRIVER_IDS
SOFT_LIMITS = {STATUS_ID: .2, **{i: .15 for i in JOINT_IDS}, **{i: .5 for i in DRIVER_IDS}}
HARD_LIMIT_S = .5
RECOVERY_STABLE_S = .2


@dataclass(frozen=True)
class FeedbackSnapshot:
    fresh: bool
    hard_failure: bool
    reason: str
    ages_s: dict
    joint_spread_s: float | None
    invalid_timestamps: dict = field(default_factory=dict)


@dataclass(frozen=True)
class FeedbackDecision:
    kind: str
    snapshot: FeedbackSnapshot

    @property
    def allow_targets(self):
        return self.kind in ('ready', 'recovered')


class FeedbackGate:
    def __init__(self, monotonic=time.monotonic, wall_time=time.time, extra_limits=None, elapsed=None):
        self.monotonic, self.wall_time = monotonic, wall_time
        self.elapsed = elapsed or monotonic
        if elapsed is None and monotonic is time.monotonic:
            self.elapsed = lambda: time.clock_gettime(time.CLOCK_BOOTTIME)
        self.limits = {**SOFT_LIMITS, **(extra_limits or {})}
        self.required_ids = tuple(self.limits)
        self.lock = threading.Lock()
        self.generated = {}
        self.boot_generated = {}
        self.invalid_timestamps = {}
        self.history = {aid:deque(maxlen=100) for aid in self.required_ids}
        self.needs_recovery = False
        self.recovery_since = None
        self.latched = False

    def observe(self, frame):
        aid = frame.arbitration_id
        if aid not in self.limits or frame.is_extended_id or frame.is_remote_frame or frame.is_error_frame:
            return
        now, wall = self.monotonic(), self.wall_time()
        stamp = frame.timestamp
        lag = wall - stamp
        # Preserve kernel queue age; merely seeing changing old packets does
        # not make a backlogged stream fresh. Rebase once onto monotonic time.
        generated = (now - max(0., lag) if math.isfinite(stamp) and stamp > 0
                     and math.isfinite(lag) and lag >= -.005 else None)
        with self.lock:
            boot_generated=self.elapsed()-max(0.,lag) if generated is not None else None
            self.generated[aid] = generated
            self.boot_generated[aid] = boot_generated
            self.history[aid].append((stamp,generated,boot_generated))
            if generated is None:
                self.invalid_timestamps[hex(aid)] = dict(
                    kernel_timestamp_s=stamp if math.isfinite(stamp) else None,
                    wall_receive_s=wall,monotonic_receive_s=now,
                    wall_minus_kernel_s=lag if math.isfinite(lag) else None)
            elif self.invalid_timestamps:
                self.invalid_timestamps.pop(hex(aid),None)

    def sample_timing(self, aid, stamp):
        """A cached SDK value inherits the monotonic timestamp of its exact kernel frame."""
        with self.lock:
            for kernel,generated,boot_generated in reversed(self.history[aid]):
                if kernel==stamp:
                    if generated is None:break
                    age=max(0.,self.monotonic()-generated,self.elapsed()-boot_generated)
                    return generated,age
        # A parser callback may have updated its cache immediately before our
        # observer runs. Retain the original kernel-age check for that race.
        age=self.wall_time()-stamp
        return self.monotonic()-age,age

    def snapshot(self, now=None):
        now = self.monotonic() if now is None else now
        with self.lock:
            records = dict(self.generated)
            boot = dict(self.boot_generated)
            invalid_timestamps = dict(self.invalid_timestamps)
        elapsed = self.elapsed()
        ages = {hex(i): (None if records.get(i) is None else max(0., now - records[i],elapsed-boot[i])) for i in self.required_ids}
        hard = [i for i in self.required_ids if ages[hex(i)] is None or ages[hex(i)] > HARD_LIMIT_S]
        stale = [i for i in self.required_ids if ages[hex(i)] is None or ages[hex(i)] >= self.limits[i]]
        stamps = [records.get(i) for i in JOINT_IDS]
        spread = max(stamps)-min(stamps) if all(s is not None for s in stamps) else None
        reason = ''
        if stale:
            reason = ', '.join(f'{hex(i)}={ages[hex(i)]*1000:.1f}ms' if ages[hex(i)] is not None
                               else f'{hex(i)}=missing/invalid' for i in stale)
        if spread is not None and spread > .05:
            reason += f' joint-group spread={spread*1000:.1f}ms'
        return FeedbackSnapshot(not stale and spread is not None and spread <= .05,
                                bool(hard), reason, ages, spread, invalid_timestamps)

    def poll(self, now=None):
        now = self.monotonic() if now is None else now
        snapshot = self.snapshot(now)
        if self.latched or snapshot.hard_failure:
            self.latched = True
            return FeedbackDecision('fault', snapshot)
        if not snapshot.fresh:
            self.needs_recovery = True
            self.recovery_since = None
            return FeedbackDecision('paused', snapshot)
        if self.needs_recovery:
            if self.recovery_since is None:
                self.recovery_since = now
            if now - self.recovery_since < RECOVERY_STABLE_S:
                return FeedbackDecision('recovering', snapshot)
            self.needs_recovery = False
            self.recovery_since = None
            return FeedbackDecision('recovered', snapshot)
        return FeedbackDecision('ready', snapshot)


class FollowClutch:
    """A fresh release must be observed after any feedback/input interruption."""
    def __init__(self):
        self.released = False

    def reset(self):
        self.released = False

    def apply_feedback(self, decision):
        if not decision.allow_targets or decision.kind == 'recovered':
            self.reset()

    def sample(self, start_pressed, stop_pressed, ready):
        if not ready or stop_pressed:
            self.reset()
            return False
        if not start_pressed:
            self.released = True
            return False
        return self.released
