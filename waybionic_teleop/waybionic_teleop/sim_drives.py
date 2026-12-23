"""Simulated MKS SERVO drives on an in-process CAN bus, standing in for the real drives."""

from collections import deque
import math

from waybionic_teleop import mks_can

MAX_STEP_S = 0.01
# Firmware V1.0.9 keeps a target behind a running move. Bench runs sent 250 targets up to one
# 120 Hz host tick of travel behind the drive without one being kept, so only a target farther
# behind than this much travel is kept here. The bench drives also kept an occasional target
# ahead of the move, which tests set as latched directly.
LATCH_MARGIN_S = 0.01


def ramp_rpm_per_s(acc):
    """Return the manual's acceleration: 1 rpm every (256 - acc) * 50 us; None when acc is 0."""
    return None if acc == 0 else 1.0 / ((256 - acc) * 50e-6)


class SimulatedServo:
    """Answer bus commands and move like an MKS SERVO42D/57D in SR_vFOC mode."""

    TEST_FAULTS = {'stalled', 'not_responding', 'disabled'}

    def __init__(self, can_id, bitrate=500000):
        self.can_id = can_id
        self.bitrate = bitrate
        self.mode = None
        self.enabled = False
        self.respond = True
        self.active = True
        self.test_fault = None
        self._enabled_before_test_fault = None
        self.heartbeat_ms = 0
        self.quiet_ms = 0.0
        self.heartbeat_stops = 0
        self.axis = 0.0
        # The raw encoder (35h) is the axis plus this shift, which a zero (92h) grows by the
        # axis it clears; power-on resets the axis to 0 at the shaft's magnetic angle.
        self.raw_shift = 0
        self.zero_set = False
        self.rpm = 0.0
        self.target = None
        self.speed = 0
        self.acc = 0
        # Firmware V1.0.9 keeps a target that reverses a running move, as on the bench, and
        # runs to it once the moves stop: at a stop, an emergency stop or the last target.
        self.latched = None

    def set_test_fault(self, fault=None):
        """Activate or clear a simulator-only drive fault."""
        if fault is not None and fault not in self.TEST_FAULTS:
            raise ValueError(f'unknown simulated drive test fault: {fault}')
        if self.test_fault == 'disabled':
            self.enabled = self._enabled_before_test_fault
            self._enabled_before_test_fault = None
        self.test_fault = fault
        if fault == 'disabled':
            self._enabled_before_test_fault = self.enabled
            self.enabled = False
            self.target, self.rpm, self.latched = None, 0.0, None

    def power_cycle(self, magnetic_angle=0):
        """Lose power and come back where the shaft is: settings, move and zero are gone."""
        self.mode, self.enabled, self.heartbeat_ms, self.quiet_ms = None, False, 0, 0.0
        if self.test_fault == 'disabled':
            self._enabled_before_test_fault = False
        self.respond, self.active = True, True
        self.target, self.rpm, self.latched, self.speed, self.acc = None, 0.0, None, 0, 0
        self.axis, self.raw_shift, self.zero_set = 0.0, int(magnetic_angle), False

    def receive(self, data, address=None):
        """Handle one command sent to address (by default this drive's ID); return the replies."""
        address = self.can_id if address is None else address
        replies = self._handle(*mks_can.parse(address, data))
        return [] if address == mks_can.BROADCAST_ID else replies

    def _handle(self, code, arguments):
        self.quiet_ms = 0.0
        if code == mks_can.READ_ENCODER and not arguments:
            value = round(self.axis).to_bytes(6, 'big', signed=True)
            return ([mks_can.frame(self.can_id, code, value)]
                    if self._responding() else [])
        if code == mks_can.READ_RAW_ENCODER and not arguments:
            value = (round(self.axis) + self.raw_shift).to_bytes(6, 'big', signed=True)
            return ([mks_can.frame(self.can_id, code, value)]
                    if self._responding() else [])
        if code == mks_can.READ_ZERO_STATUS and not arguments:
            value = [2, 1 if self.zero_set else 2]
            return ([mks_can.frame(self.can_id, code, value)]
                    if self._responding() else [])
        if code == mks_can.SET_MODE and len(arguments) == 1:
            self.mode, status = arguments[0], 1
        elif code == mks_can.SET_RESPONSE and len(arguments) == 2:
            self.respond, self.active, status = bool(arguments[0]), bool(arguments[1]), 1
        elif code == mks_can.SET_HEARTBEAT and len(arguments) == 4:
            self.heartbeat_ms, status = int.from_bytes(arguments, 'big'), 1
        elif code == mks_can.SET_ZERO and not arguments:
            self.raw_shift += round(self.axis)
            self.axis, self.rpm, self.target, self.latched, status = 0.0, 0.0, None, None, 1
            self.zero_set = True
        elif code == mks_can.ENABLE and len(arguments) == 1:
            self.enabled = bool(arguments[0])
            if self.test_fault == 'disabled':
                # The fault holds the drive off; clearing it leaves the host's latest request.
                self._enabled_before_test_fault, self.enabled = self.enabled, False
            status = 1
            if not self.enabled:
                self.target, self.rpm, self.latched = None, 0.0, None
        elif code == mks_can.ABSOLUTE_AXIS and len(arguments) == 6:
            status = self.start_move(arguments)
        elif code == mks_can.EMERGENCY_STOP and not arguments:
            self.target, self.rpm, status = None, 0.0, 1
            self._run_latched()
        elif code == mks_can.SET_BITRATE and len(arguments) == 1:
            rates = {value: rate for rate, value in mks_can.BITRATES.items()}
            status = int(arguments[0] in rates)
            # The reply still goes out at the old rate.
            reply = [mks_can.frame(self.can_id, code, [status])]
            self.bitrate = rates.get(arguments[0], self.bitrate)
            return reply if self._responding() else []
        elif code == mks_can.SET_CAN_ID and len(arguments) == 2:
            new_id = int.from_bytes(arguments, 'big')
            status = int(1 <= new_id <= 0x7FF)
            reply = [mks_can.frame(self.can_id, code, [status])]
            if status:
                self.can_id = new_id
            return reply if self._responding() else []
        else:
            return []
        return [mks_can.frame(self.can_id, code, [status])] if self._responding() else []

    def _responding(self):
        return self.respond and self.test_fault != 'not_responding'

    def start_move(self, arguments):
        if not self.enabled or self.mode != mks_can.MODE_SR_VFOC:
            return 0
        self.speed = min(int.from_bytes(arguments[:2], 'big'), mks_can.MAX_SPEED_RPM)
        self.acc = arguments[2]
        # F5 with speed 0 stops; acc 0 makes the stop immediate without releasing the shaft.
        if not self.speed:
            self.target = None
            if not self.acc:
                self.rpm = 0.0
                return 1 if self._run_latched() else 2
            return 1
        target = int.from_bytes(arguments[3:], 'big', signed=True)
        margin = abs(self.rpm) / 60.0 * mks_can.COUNTS_PER_REV * LATCH_MARGIN_S
        if (self.rpm * (target - self.axis) < 0 and abs(target - self.axis) > margin
                and self.latched is None):
            self.latched = (target, self.speed, self.acc)
        self.target = target
        return 1

    def _run_latched(self):
        """Start the move to a latched target, as V1.0.9 does once its moves stop."""
        if self.latched is None:
            return False
        (self.target, self.speed, self.acc), self.latched = self.latched, None
        return True

    def step(self, dt):
        """Advance the motor by dt seconds and return any frames it sends unprompted."""
        frames = []
        # Short steps keep a long pause exact, and the heartbeat still sees all of it.
        while dt > 0.0:
            if self.target is None and not self.rpm:
                self.quiet_ms += dt * 1000.0
                break
            part = min(dt, MAX_STEP_S)
            frames += self._advance(part)
            dt -= part
        return frames

    def _advance(self, dt):
        self.quiet_ms += dt * 1000.0
        if self.heartbeat_ms and self.quiet_ms > self.heartbeat_ms and (
                self.target is not None or self.rpm):
            self.target, self.rpm = None, 0.0
            self.heartbeat_stops += 1
        ramp = ramp_rpm_per_s(self.acc)
        goal = 0.0
        if self.target is not None:
            remaining = (self.target - self.axis) / mks_can.COUNTS_PER_REV
            # Fastest speed that can still stop at the target with this acceleration.
            reachable = math.inf if ramp is None else math.sqrt(120.0 * ramp * abs(remaining))
            goal = math.copysign(min(self.speed, reachable), remaining)
        if ramp is None:
            self.rpm = goal
        else:
            change = ramp * dt
            self.rpm += min(max(goal - self.rpm, -change), change)
        if self.test_fault == 'stalled':
            return []
        move = self.rpm / 60.0 * dt * mks_can.COUNTS_PER_REV
        if self.target is None:
            self.axis += move
            return []
        remaining = self.target - self.axis
        if abs(remaining) < 0.5 or (move * remaining > 0 and abs(move) >= abs(remaining)):
            self.axis, self.rpm, self.target = float(self.target), 0.0, None
            if self._run_latched():
                return []
            if self._responding() and self.active:
                return [mks_can.frame(self.can_id, mks_can.ABSOLUTE_AXIS, [2])]
            return []
        self.axis += move
        return []


class SimulatedBus:
    """Deliver frames to simulated drives and queue their replies like a CAN receive buffer."""

    def __init__(self, drives, bitrate):
        self.drives = {drive.can_id: drive for drive in drives}
        self.bitrate = bitrate
        self.replies = deque()
        self.frames = 0
        self.bits = 0
        self.errors = 0

    def send(self, can_id, data):
        """Deliver a frame; return False if no drive could take it."""
        self._count(data)
        if can_id == mks_can.BROADCAST_ID:
            try:
                for drive in self.drives.values():
                    drive.receive(data, can_id)
            except ValueError:
                self.errors += 1
                return False
            return bool(self.drives)
        drive = self.drives.get(can_id)
        if drive is None:
            self.errors += 1
            return False
        try:
            replies = drive.receive(data)
        except ValueError:
            self.errors += 1
            return False
        self._queue(can_id, replies)
        if drive.can_id != can_id:
            # It took a new CAN ID.
            self.drives = {drive.can_id: drive for drive in self.drives.values()}
        return True

    def receive(self):
        """Return the next (can_id, data) reply, or None when the buffer is empty."""
        return self.replies.popleft() if self.replies else None

    def step(self, dt):
        for can_id, drive in self.drives.items():
            self._queue(can_id, drive.step(dt))

    def shutdown(self):
        """Nothing to release; matches the real bus."""

    def _queue(self, can_id, replies):
        for reply in replies:
            self._count(reply)
            self.replies.append((can_id, reply))

    def _count(self, data):
        self.frames += 1
        self.bits += mks_can.frame_bits(data)
