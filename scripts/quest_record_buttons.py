"""Quest Touch episode shortcuts. Motion buttons must be released throughout."""
from collections import deque
import time

from quest_world import INPUT_GAP_S


class EpisodeButtons:
    HOLD_S = .7
    RELEASED = .2
    PRESSED = .8

    def __init__(self, reader):
        self.reader = reader
        self.actions = deque(maxlen=1)
        self.generation = None
        self.armed = False
        self.hold = None

    def sample(self, sequence, received, poses, buttons):
        *_, generation = self.reader.packet()
        sample = self.reader.frame_context()['quest_sample_s']
        valid = (generation == self.generation and 0 <= time.monotonic()-received <= INPUT_GAP_S
                 and {'head','l','r'} <= poses.keys()
                 and not any(buttons.get(key) for key in ('X','A','Y','B')))
        self.generation = generation
        if not valid:
            self.armed = False
            self.hold = None
            return
        left, = buttons['leftGrip']
        right, = buttons['rightGrip']
        if left <= self.RELEASED and right <= self.RELEASED:
            self.armed = True
            self.hold = None
        elif self.armed:
            if left > self.RELEASED and right > self.RELEASED:
                self.armed = False
                self.hold = None
                return
            action = 'next' if left >= self.PRESSED else 'redo' if right >= self.PRESSED else None
            if action is None:
                self.hold = None
            elif self.hold is None or self.hold[0] != action:
                self.hold = action, received, sample
            elif (received-self.hold[1] >= self.HOLD_S and sample-self.hold[2] >= self.HOLD_S):
                self.actions.append((action, self.hold[1], received))
                self.armed = False
                self.hold = None

    def pending(self, episode_started_ns):
        try:
            action, started, received = self.actions.popleft()
        except IndexError:
            return None
        if round(started*1e9) >= episode_started_ns and 0 <= time.monotonic()-received <= INPUT_GAP_S:
            return action
        return None
