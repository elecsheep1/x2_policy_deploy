"""Offline handover protocol model. No ROS, services, or hardware output.
An integration must supply trustworthy observations; this is not a watchdog.
"""
from copy import deepcopy
from enum import Enum
import math

NAMES = tuple(f"{side}_{part}_joint" for side in ("left", "right")
              for part in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw",
                           "elbow", "wrist_yaw", "wrist_pitch", "wrist_roll"))

class Phase(Enum):
    OBSERVE = "observe"
    READY = "ready"
    OWNED = "owned"
    FAULT = "fault"
    RELEASE_PENDING = "release_pending"
    RELEASED = "released"

class Handover:
    """Preserve MC commands and require explicit ownership/release evidence.

    No motor-limit validation is implied. No transition stops or starts MC.
    Release requires an EXTERNAL acknowledged stop of this publisher followed
    by observation of MC ownership. A timeout cannot authorize resuming output.
    """
    def __init__(self):
        self.phase = Phase.OBSERVE
        self.seed = None
        self.reason = ""
        self.fresh_at = None
        self.sequence = None
        self.sequence_at = None
        self.last_time = None

    def _time(self, now):
        if not math.isfinite(now) or (self.last_time is not None and now < self.last_time):
            raise ValueError("monotonic time required")
        self.last_time = now

    def observe_mc(self, commands, *, now, age_s, mc_publishers):
        self._time(now)
        if self.phase is not Phase.OBSERVE:
            raise RuntimeError("snapshot only accepted before arming")
        if mc_publishers != 1 or not math.isfinite(age_s) or not 0 <= age_s <= .1:
            raise ValueError("one fresh MC command publisher required")
        if len(commands) != 14:
            raise ValueError("14 commands required")
        for name, joint in zip(NAMES, commands):
            if joint["name"] != name:
                raise ValueError("joint identity/order mismatch")
            for field in ("position", "velocity", "effort", "stiffness", "damping"):
                if not math.isfinite(joint[field]):
                    raise ValueError("nonfinite command")
            if joint["stiffness"] < 0 or joint["damping"] < 0:
                raise ValueError("negative gain")
        self.seed = deepcopy(commands)
        self.fresh_at = now - age_s
        self.phase = Phase.READY

    def acquire(self, *, now, mc_publishers, external_stop_confirmed,
                independent_stop_ready):
        self._time(now)
        if self.phase is not Phase.READY:
            raise RuntimeError("not ready")
        if now - self.fresh_at > .1 or mc_publishers != 0 or not external_stop_confirmed or not independent_stop_ready:
            raise RuntimeError("fresh handover, exclusive ownership and independent stop required")
        self.phase = Phase.OWNED
        # Exact command continuity: do not substitute measured positions,
        # change gains, or add trajectories during acquisition.
        return deepcopy(self.seed)

    def feedback(self, *, now, sequence, valid=True):
        self._time(now)
        if self.phase not in (Phase.OWNED, Phase.FAULT):
            raise RuntimeError("not owning output")
        if not valid:
            self.fault("invalid feedback")
            return
        if self.sequence is not None:
            delta = (sequence - self.sequence) & 0xffffffff
            if delta == 0:
                return  # duplicates do not refresh either watchdog
            if delta >= 0x80000000:
                self.fault("feedback sequence regressed")
                return
        self.sequence = sequence
        self.sequence_at = self.fresh_at = now

    def check(self, *, now, mc_publishers):
        self._time(now)
        if self.phase is Phase.OWNED:
            if mc_publishers:
                self.fault("unexpected MC publisher; ownership conflict")
            elif now - self.fresh_at > .1:
                self.fault("feedback timeout")
        return self.phase

    def fault(self, reason):
        if self.phase is Phase.OWNED:
            self.phase = Phase.FAULT
            self.reason = reason
        # Deliberately does not manufacture or publish damping commands.
        # A tested hardware supervisor must implement the response.

    def request_release(self):
        if self.phase not in (Phase.OWNED, Phase.FAULT):
            raise RuntimeError("not owning output")
        self.phase = Phase.RELEASE_PENDING

    def confirm_release(self, *, custom_publisher_stopped, mc_publishers,
                        fresh_mc_command_seen):
        if self.phase is not Phase.RELEASE_PENDING:
            raise RuntimeError("release not requested")
        if not custom_publisher_stopped or mc_publishers != 1 or not fresh_mc_command_seen:
            raise RuntimeError("release incomplete; do not claim MC recovery")
        self.phase = Phase.RELEASED
