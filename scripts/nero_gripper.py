"""Bounded Quest-trigger gripper planning and passive fault evidence."""
from dataclasses import dataclass, asdict
import copy
import math
import struct
import threading
import time

GRIPPER_ID = 0x2A8
TOGGLE_GRIPPER_SPEED_MM_S = 1000.
# Local observation allowances. The right 100 mm gripper reports 100.287 mm
# at rest. These margins apply to encoder readings only, never to a command.
DEVICE_ENDPOINT_MARGIN_M = .0001
DEVICE_100MM_OPEN_MARGIN_M = .0005
GRIPPER_FAULTS = ('voltage_too_low','motor_overheating','driver_overcurrent',
                  'driver_overheating','sensor_status','driver_error_status')


@dataclass(frozen=True)
class GripperSettings:
    enabled: bool = False
    open_mm: float = 70.
    closed_mm: float = 0.
    speed_mm_s: float = 5.
    accel_mm_s2: float = 20.
    force_n: float = 1.
    max_width_mm: float = 70.
    toggle: bool = False

    def __post_init__(self):
        if self.max_width_mm not in (70.,100.):raise ValueError("gripper-max-width-mm must be70 or100")
        max_speed = TOGGLE_GRIPPER_SPEED_MM_S if self.toggle else 10.
        for name,value,low,high in [('open-mm',self.open_mm,0,self.max_width_mm),('closed-mm',self.closed_mm,0,self.max_width_mm),
                ('speed-mm-s',self.speed_mm_s,.1,max_speed),('accel-mm-s2',self.accel_mm_s2,.1,100),
                ('force-n',self.force_n,.1,1)]:
            if not math.isfinite(value) or not low<=value<=high:
                raise ValueError(f'gripper-{name} must be finite and in{low}..{high}')
        if self.closed_mm>=self.open_mm: raise ValueError('gripper-closed-mm must be less than gripper-open-mm')

    def as_dict(self):return asdict(self)


def trigger_value(buttons,hand):
    key='rightTrig' if hand=='right' else 'leftTrig'
    raw=buttons.get(key)
    if isinstance(raw,(tuple,list)):
        raw=raw[0] if len(raw)==1 else None
    if isinstance(raw,bool) or not isinstance(raw,(int,float)) or not math.isfinite(raw) or not 0<=raw<=1:
        raise ValueError(f'Missing/invalid tracked {key}; gripper remains held')
    return float(raw)


class GripperPlanner:
    def __init__(self,settings,width):
        self.settings=settings
        self.reset(width)

    def reset(self,width):
        if not math.isfinite(width) or not 0<=width<=self.settings.max_width_mm/1000: raise ValueError('Invalid measured gripper width')
        self.last=float(width);self.velocity=0.

    def step(self,trigger,observed,dt):
        if not math.isfinite(trigger) or not 0<=trigger<=1:raise ValueError('Invalid trigger')
        if not math.isfinite(observed) or not 0<=observed<=self.settings.max_width_mm/1000:raise ValueError('Invalid gripper observation')
        if abs(observed-self.last)>.010:raise ValueError('gripper following error >10mm')
        dt=min(max(dt,.005),.04);s=self.settings
        desired=(s.open_mm+(s.closed_mm-s.open_mm)*trigger)/1000
        distance=desired-self.last;accel=s.accel_mm_s2/1000;speed=s.speed_mm_s/1000
        # Leave distance for braking after this command step; a moving target
        # may be overshot while decelerating, but physical width bounds remain.
        braking_speed=max(0.,math.sqrt((accel*dt)**2+2*accel*abs(distance))-accel*dt)
        wanted=math.copysign(min(speed,braking_speed,abs(distance)/dt),distance)
        velocity=min(max(wanted,self.velocity-accel*dt),self.velocity+accel*dt)
        width=self.last+velocity*dt
        if not -1e-10<=width<=self.settings.max_width_mm/1000+1e-10:raise ValueError('gripper cannot brake inside physical width range')
        self.last,self.velocity=min(self.settings.max_width_mm/1000,max(0.,width)),velocity
        return self.last


class ToggleGripperPlanner:
    """Alternate opening and closing on trigger presses, with paced width commands."""

    def __init__(self, settings, width):
        self.settings = settings
        self.open_next = True
        self.reset(width)

    def reset(self, width):
        if not math.isfinite(width) or not 0 <= width <= self.settings.max_width_mm/1000:
            raise ValueError('Invalid measured gripper width')
        self.last = float(width)
        self.target = self.last
        self.trigger_released = False

    def step(self, trigger, observed, dt):
        if not math.isfinite(trigger) or not 0 <= trigger <= 1:
            raise ValueError('Invalid trigger')
        if not math.isfinite(observed) or not 0 <= observed <= self.settings.max_width_mm/1000:
            raise ValueError('Invalid gripper observation')
        if trigger <= .20:
            self.trigger_released = True
        elif trigger >= .65 and self.trigger_released:
            self.target = (self.settings.open_mm if self.open_next else self.settings.closed_mm)/1000
            self.open_next = not self.open_next
            self.trigger_released = False

        # Bound each step and keep the command close to the measured width.
        # An object can stop the fingers while the driver maintains grip force.
        period = .020
        speed_m_s = self.settings.speed_mm_s/1000
        step = speed_m_s * min(max(dt, 0.), period)
        lead = max(.004, speed_m_s*period)
        low = max(-step, min(0., observed-lead-self.last))
        high = min(step, max(0., observed+lead-self.last))
        self.last += max(low, min(high, self.target-self.last))
        return self.last


class GripperFaultMonitor:
    def __init__(self):
        self.lock=threading.Lock();self.latest=None;self.first_fault=None

    def observe(self,frame):
        if (frame.arbitration_id!=GRIPPER_ID or frame.is_extended_id or frame.is_remote_frame
                or frame.is_error_frame or frame.is_fd or len(frame.data)!=8):return
        payload=bytes(frame.data);position,force,code,mode=struct.unpack('>ihBB',payload)
        faults=[name for bit,name in enumerate(GRIPPER_FAULTS) if code&(1<<bit)]
        packet={'raw':payload.hex(),'kernel_timestamp_s':frame.timestamp,'width_m':position*1e-6,
                'force_N':force*1e-3,'status_code':code,'mode':mode,'active_faults':faults,
                'enabled':bool(code&0x40),'homed':bool(code&0x80)}
        with self.lock:
            self.latest=packet
            if faults and self.first_fault is None:self.first_fault=packet

    def snapshot(self):
        with self.lock:return copy.deepcopy({'latest':self.latest,'first_fault':self.first_fault})

    @property
    def faulted(self):
        with self.lock:return self.first_fault is not None


class StaleGripperFeedback(ValueError):
    """The packet has aged out of the soft feedback window."""


def checked_gripper_width(message,now=None,max_width_mm=70.,age_s=None,measurement_tolerance_m=0.,
                          *,open_tolerance_m=None):
    now=time.time() if now is None else now
    if message is None:raise ValueError('gripper feedback missing/stale')
    age=now-message.timestamp if age_s is None else age_s
    if .2<=age<.5:
        raise StaleGripperFeedback(f'gripper feedback stale (age {age:.3f}s)')
    if not 0<=age<.2:raise ValueError(f'gripper feedback missing/stale (age {age:.3f}s)')
    if max_width_mm not in (70.,100.):raise ValueError('Unsupported configured gripper range')
    if message.msg.mode!='width':
        raise ValueError(f'gripper feedback mode={message.msg.mode!r}; width mode required')
    if open_tolerance_m is None:
        open_tolerance_m=measurement_tolerance_m
    open_cap=DEVICE_100MM_OPEN_MARGIN_M if max_width_mm==100 else DEVICE_ENDPOINT_MARGIN_M
    if not (0<=measurement_tolerance_m<=DEVICE_ENDPOINT_MARGIN_M and 0<=open_tolerance_m<=open_cap):
        raise ValueError('invalid gripper encoder tolerance')
    faults=[name for name in GRIPPER_FAULTS if bool(getattr(message.msg.foc_status,name,False))]
    if faults:raise ValueError('gripper drive fault: '+', '.join(faults))
    low,high=-measurement_tolerance_m,max_width_mm/1000+open_tolerance_m
    if not math.isfinite(message.msg.value) or not low<=message.msg.value<=high:
        raise ValueError(f'gripper feedback width={message.msg.value*1000:g}mm outside '
                         f'accepted encoder range [{low*1000:g}, {high*1000:g}]mm '
                         f'(command range 0..{max_width_mm:g}mm)')
    return float(message.msg.value)
