"""The simulated drives on a CAN interface follow a change of CAN ID."""

from collections import deque
import threading

from waybionic_teleop import mks_can
from waybionic_teleop.mks_drive_sim import serve
from waybionic_teleop.sim_drives import SimulatedServo


class ScriptedBus:
    """Hand over scripted commands, then stop the simulation."""

    def __init__(self, frames, stop):
        self.frames, self.stop, self.sent, self.errors = deque(frames), stop, [], 0

    def receive(self, timeout=0.0):
        if self.frames:
            return self.frames.popleft()
        self.stop.set()
        return None

    def send(self, can_id, data):
        self.sent.append((can_id, bytes(data)))


def test_a_drive_answers_on_its_new_can_id():
    stop = threading.Event()
    servos = {1: SimulatedServo(1), 2: SimulatedServo(2)}
    bus = ScriptedBus([(1, mks_can.set_can_id(1, 5)), (5, mks_can.read_encoder(5)),
                       (1, mks_can.read_encoder(1))], stop)
    serve(bus, servos, stop)
    assert sorted(servos) == [2, 5] and bus.errors == 0
    # The change is acknowledged on the old ID; the old ID is silent afterwards.
    assert [(can_id, data[0]) for can_id, data in bus.sent] == [
        (1, mks_can.SET_CAN_ID), (5, mks_can.READ_ENCODER)]
