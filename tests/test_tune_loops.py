"""Offline guard tests: python -B -m unittest discover -s tests -p test_tune_loops.py -v.

The CAN factory is forbidden. Only an in-memory bus and a simulated clock are
used; these tests check stop behavior, not motor dynamics or PID performance.
"""
from collections import deque
import importlib.util
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "host"))
HAVE_CAN = importlib.util.find_spec("can") is not None
if HAVE_CAN:
    import can
    import protocol as p
    import servo_host
    import tune_loops as tuning


class Clock:
    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now


class ScriptedBus:
    """Reply using real protocol bytes; inject a hazard after motion starts."""

    def __init__(self, clock, hazard=None):
        self.clock = clock
        self.hazard = hazard
        self.rx = deque()
        self.sent = []
        self.mode = p.MODE_VELOCITY
        self.origin = 10.0
        self.recv_count = 0

    def enqueue(self, key, data):
        self.rx.append(can.Message(arbitration_id=p.ids(1)[key],
                                   data=data, is_extended_id=False))

    def send(self, msg):
        self.sent.append((self.clock.now, msg.arbitration_id, bytes(msg.data)))
        active = self.clock.now >= 0.35
        d = msg.data
        if msg.arbitration_id == p.ids(1)["vel"]:
            if active and self.hazard == "no_feedback":
                return
            velocity = struct.unpack("<iI", d)[0]
            position = round(self.origin / p.POS_LSB)
            if active and self.hazard == "speed":
                velocity = -31  # -3.1 rad/s exceeds the 3.0 rad/s guard.
            if active and self.hazard == "travel":
                position += 50001  # Origin-relative travel exceeds 5 rad.
            self.enqueue("fb", struct.pack("<ihh", position, velocity, 0))
        elif msg.arbitration_id == p.ids(1)["mgmt"]:
            cmd, seq = d[:2]
            if cmd in (p.CMD_DISABLE, p.CMD_SET_MODE):
                if cmd == p.CMD_SET_MODE:
                    self.mode = d[2]
                self.enqueue("ack", bytes([cmd, seq, 0, 2, 0, 0, 0, 0]))
            elif cmd == p.CMD_GET_CURRENT_STATE:
                if active and self.hazard == "no_current":
                    return
                currents = {"id": 0, "iq": 100, "iq_ref": 100}
                if active and self.hazard in currents:
                    currents[self.hazard] = -1501
                self.enqueue("current", struct.pack("<hhhh", currents["id"],
                             currents["iq"], currents["iq_ref"], 100))
            elif cmd == p.CMD_GET_STATUS:
                if active and self.hazard == "no_status":
                    return
                fault = 2 if active and self.hazard == "fault" else 0
                state = 3 if fault else 2
                mode = p.MODE_MOTION if active and self.hazard == "wrong_mode" else self.mode
                inner = 0 if active and self.hazard == "voltage_mode" else 1
                self.enqueue("status", struct.pack("<BHHhB", state, fault,
                             2400, 250, (mode << 5) | (inner << 7)))
            else:
                raise AssertionError(f"Unexpected management command: {cmd}")
        else:
            raise AssertionError(f"Unexpected transmitted CAN ID: {msg.arbitration_id}")

    def recv(self, timeout=0):
        self.recv_count += 1
        if self.recv_count > 10000:
            raise AssertionError("Trial did not terminate under simulated time")
        self.clock.now += 0.001
        if self.clock.now >= 0.35 and self.hazard == "recv_error":
            self.hazard = None  # Allow subsequent DISABLE acknowledgement.
            raise OSError("simulated receive failure")
        return self.rx.popleft() if self.rx else None


@unittest.skipUnless(HAVE_CAN, "python-can unavailable")
class TuningGuardTests(unittest.TestCase):
    def setUp(self):
        # Fail closed even if a later edit accidentally constructs a real Rig.
        self.forbid_bus = mock.patch.object(tuning.can, "Bus",
            side_effect=AssertionError("Hardware access is forbidden in this test"))
        self.forbid_bus.start()
        self.addCleanup(self.forbid_bus.stop)

    def trial(self, hazard=None):
        clock = Clock()
        bus = ScriptedBus(clock, hazard)
        rig = tuning.Rig.__new__(tuning.Rig)
        rig.bus = bus
        rig.client = servo_host.CommandClient(bus, 1)
        rig.inspect = mock.Mock(return_value={"status": {
            "fault": 0, "state": 2, "inner_loop": 1, "vbus": 24.0}})
        rig.gains = mock.Mock(return_value={"kp": 0.003, "ki": 0.0, "kd": 0.0})
        rig.feedback = mock.Mock(return_value={"pos": bus.origin, "vel": 0.0})
        rig.stop = mock.Mock(wraps=rig.stop)
        args = SimpleNamespace(mode="velocity", kp=0.003, ki=0.0,
            amplitude=0.5, seconds=0.3, vmax=0.5, speed_guard=3.0,
            travel_guard=5.0, current_guard=1.5)
        result = {}
        with mock.patch.object(tuning, "time", clock), \
             mock.patch.object(servo_host, "time", clock):
            try:
                rig.run(args, result)
            except (RuntimeError, OSError) as exc:
                error = exc
            else:
                error = None
        return rig, bus, result, error

    def assert_stopped(self, rig, bus, result):
        self.assertEqual(rig.stop.call_count, 2)  # Before setup and on exit.
        disables = [(i, frame) for i, frame in enumerate(bus.sent)
                    if frame[1] == p.ids(1)["mgmt"] and frame[2][0] == p.CMD_DISABLE]
        self.assertEqual(len(disables), 2)
        self.assertEqual(disables[-1][0], len(bus.sent) - 1)
        self.assertEqual(result["stop_ack"]["cmd"], p.CMD_DISABLE)
        self.assertEqual(result["stop_ack"]["result"], 0)
        self.assertTrue(any(e["kind"] == "command" and e["target"] != 0
                            for e in result["events"]), "Hazard must occur after motion starts")

    def test_success_returns_to_zero_and_disables(self):
        rig, bus, result, error = self.trial()
        self.assertIsNone(error)
        self.assert_stopped(rig, bus, result)
        commands = [e for e in result["events"] if e["kind"] == "command"]
        self.assertEqual({e["segment"] for e in commands}, set(range(5)))
        self.assertEqual(commands[-1]["target"], 0.0)
        self.assertIn("after", result)

    def test_fault_or_changed_control_mode_disables(self):
        for hazard in ("fault", "wrong_mode", "voltage_mode"):
            with self.subTest(hazard=hazard):
                rig, bus, result, error = self.trial(hazard)
                self.assertIn("Status guard", str(error))
                self.assert_stopped(rig, bus, result)
                self.assertEqual(result["events"][-1]["kind"], "status")
                self.assertIn("trial_error", result)

    def test_speed_and_origin_relative_travel_disables(self):
        for hazard in ("speed", "travel"):
            with self.subTest(hazard=hazard):
                rig, bus, result, error = self.trial(hazard)
                self.assertIn("Speed/travel guard", str(error))
                self.assert_stopped(rig, bus, result)
                self.assertEqual(result["events"][-1]["kind"], "feedback")

    def test_measured_d_q_or_requested_current_disables(self):
        for field in ("id", "iq", "iq_ref"):
            with self.subTest(field=field):
                rig, bus, result, error = self.trial(field)
                self.assertIn("Current guard", str(error))
                self.assert_stopped(rig, bus, result)
                self.assertAlmostEqual(result["events"][-1][field], -1.501)

    def test_each_missing_stream_disables_despite_other_live_streams(self):
        for hazard in ("no_feedback", "no_current", "no_status"):
            with self.subTest(hazard=hazard):
                rig, bus, result, error = self.trial(hazard)
                self.assertIn("freshness guard", str(error))
                self.assert_stopped(rig, bus, result)
                self.assertLess(bus.clock.now, 0.8)
                self.assertNotIn("after", result)

    def test_receive_exception_disables_and_preserves_error(self):
        rig, bus, result, error = self.trial("recv_error")
        self.assertIsInstance(error, OSError)
        self.assertIn("simulated receive failure", result["trial_error"])
        self.assert_stopped(rig, bus, result)


if __name__ == "__main__":
    unittest.main()
