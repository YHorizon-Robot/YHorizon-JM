"""No hardware required: python -m unittest discover -s tests -p test_current_protocol.py."""
import importlib.util
import math
import os
from pathlib import Path
import queue
import struct
import sys
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "host"))
import protocol as p

HAVE_CAN = importlib.util.find_spec("can") is not None
HAVE_GUI = all(importlib.util.find_spec(m) for m in ("can", "PySide6", "pyqtgraph"))


class ProtocolTests(unittest.TestCase):
    def test_config_pages_and_nondefault_scale(self):
        config = p.unpack_current_config(struct.pack("<BBHHH", 0, 17, 2000, 5000, 500))
        config.update(p.unpack_current_config(struct.pack("<BBHHH", 1, 18, 7477, 16211, 20000)))
        self.assertEqual(config["i_limit"], 2.0)
        self.assertEqual(config["kp"], 7.477)
        self.assertEqual(config["ki"], 16211)
        self.assertEqual(p.current_scale(config), 4.0)
        self.assertEqual(p.current_command_to_pu(1, config), 0.25)
        config.update(kt=0.2, gear=1.0)
        data = p.pack_motion(0, 0, p.current_command_to_nm(-1, config))
        self.assertAlmostEqual(struct.unpack("<ihh", data)[2] * p.TORQUE_LSB, -0.2, delta=p.TORQUE_LSB)

    def test_unknown_invalid_config_and_limits(self):
        for config in (None, {}, {"i_limit": 5, "v_limit": 0}, {"i_limit": math.nan, "v_limit": .5}):
            with self.assertRaises(ValueError):
                p.current_command_to_pu(1, config)
        for amps, limit in [(2.001, 2), (10.001, 10), (math.nan, 5), (math.inf, 5)]:
            with self.assertRaises(ValueError):
                p.current_command_to_pu(amps, {"i_limit": limit, "v_limit": .5})
        self.assertEqual(p.current_command_to_pu(5, {"i_limit": 5, "v_limit": .5}), .5)
        self.assertEqual(p.current_command_to_pu(10, {"i_limit": 10, "v_limit": .5}), .5)

    def test_signed_current_telemetry(self):
        result = p.unpack_current_state(struct.pack("<hhhh", -1234, 2345, -5000, -1234))
        self.assertEqual(result["id"], -1.234)
        self.assertEqual(result["iq"], 2.345)
        self.assertEqual(result["iq_ref"], -5)
        self.assertAlmostEqual(result["vq"], -.1234)

    def test_legacy_status_never_infers_inner_loop(self):
        for mode in range(3):
            for inner in range(2):
                frame = struct.pack("<BHHhB", 2, 0, 2400, 0, mode * 32 + inner * 128)
                legacy = p.unpack_status(frame)
                modern = p.unpack_status(frame, supports_current=True)
                self.assertIsNone(legacy["inner_loop"])
                self.assertEqual(legacy["mode"], mode)
                self.assertEqual(legacy["warn"], 0)
                self.assertEqual(modern["inner_loop"], inner)

    def test_capability_and_fault_names(self):
        self.assertFalse(p.unpack_device_info(bytes([9, 1, 0, 2, 1, 3, 1, 1]))["current_loop"])
        self.assertTrue(p.unpack_device_info(bytes([9, 1, 0, 2, 1, 11, 1, 2]))["current_loop"])
        self.assertIn("CURRENT_SAMPLE_FAULT", p.fault_name(1 << 11))
        self.assertIn("OVER_CURRENT", p.fault_name(2))


@unittest.skipUnless(HAVE_CAN, "python-can unavailable")
class WorkerAndCliTests(unittest.TestCase):
    def test_worker_requires_capability_and_tags_node(self):
        import can
        from can_worker import CanWorker
        rx = queue.Queue()
        worker = CanWorker(None, 1, rx)
        def deliver(aid, data):
            worker._handle_rx(can.Message(arbitration_id=aid, data=data, is_extended_id=False))
        state = bytes(8)
        deliver(0x401, state)
        self.assertTrue(rx.empty())
        deliver(0x281, bytes([9, 1, 0, 2, 1, 11, 1, 2]))
        self.assertEqual(rx.get()[0], "info")
        deliver(0x401, state)
        kind, payload = rx.get()
        self.assertEqual((kind, payload["node_id"]), ("current", 1))
        worker.set_node_id(2)
        deliver(0x401, state)
        deliver(0x402, state)
        self.assertTrue(rx.empty())
        deliver(0x382, struct.pack("<BHHhB", 2, 0, 2400, 0, 128))
        self.assertIsNone(rx.get()[1]["inner_loop"])

    def test_cli_setup_waits_for_ack_and_rejects_bad_ack(self):
        import can
        from servo_host import CommandClient
        class Bus:
            def __init__(self):
                self.sent = []
                self.rx = []
                self.fail_gains = False
            def send(self, msg):
                self.sent.append(msg)
                cmd = p.CMD_SET_GAINS if msg.arbitration_id == 0x181 else msg.data[0]
                result = 3 if self.fail_gains and cmd == p.CMD_SET_GAINS else 0
                self.rx.append(can.Message(arbitration_id=0x281, is_extended_id=False,
                                           data=bytes([cmd, msg.data[1], result, 2, 0, 0, 0, 0])))
            def recv(self, timeout=0):
                return self.rx.pop(0) if self.rx else None
        bus = Bus()
        client = CommandClient(bus, 1)
        client.motion_setup(0, 0)
        self.assertEqual([m.arbitration_id for m in bus.sent], [0x201, 0x181])
        self.assertEqual(bus.sent[0].data[0], p.CMD_SET_MODE)
        self.assertEqual(bus.sent[1].data[2:], bytes(6))
        bus.fail_gains = True
        with self.assertRaises(RuntimeError):
            client.motion_setup(0, 0)
        self.assertFalse(any(m.arbitration_id == 0x101 for m in bus.sent))

    def test_stop_current_discards_pending_motion_and_sends_zero_synchronously(self):
        from can_worker import CanWorker
        class Bus:
            def __init__(self): self.sent = []
            def send(self, msg): self.sent.append(msg)
        bus = Bus()
        worker = CanWorker(bus, 1, queue.Queue())
        worker.send(0x101, p.pack_motion(0, 0, .2))
        worker.send(0x201, p.pack_mgmt(p.CMD_GET_STATUS, 1))
        worker.set_cyclic(True, 200, 0x101, lambda: p.pack_motion(0, 0, .2))
        worker.stop_current()
        self.assertFalse(worker.is_cyclic())
        self.assertEqual(len(bus.sent), 1)
        self.assertEqual(bus.sent[0].arbitration_id, 0x4C1)
        self.assertEqual(bytes(bus.sent[0].data), bytes(8))
        self.assertEqual(worker.tx_q.get_nowait()[0], 0x201)
        self.assertTrue(worker.tx_q.empty())

    def test_cli_current_once_and_legacy_end_to_end(self):
        import argparse
        import can
        import contextlib
        import io
        import servo_host
        class Bus:
            def __init__(self, modern): self.modern, self.sent, self.rx = modern, [], []
            def enqueue(self, aid, data):
                self.rx.append(can.Message(arbitration_id=aid, data=data, is_extended_id=False))
            def send(self, msg):
                self.sent.append(msg)
                d = msg.data
                if msg.arbitration_id == 0x201:
                    cmd, seq = d[:2]
                    if cmd == p.CMD_GET_DEVICE_INFO:
                        self.enqueue(0x281, bytes([cmd, seq, 0 if self.modern else 1, 2, 1, 11, 1, 2]))
                    elif cmd == p.CMD_GET_STATUS:
                        self.enqueue(0x381, struct.pack("<BHHhB", 2, 0, 2400, 0, 128 if self.modern else 0))
                    elif cmd == p.CMD_GET_CURRENT_CONFIG:
                        values = (5000, 4500, 300) if d[2] == 0 else ((230, 800, 1) if d[2] == 2 else (4486, 9726, 20000))
                        self.enqueue(0x441, struct.pack("<BBHHH", d[2], seq, *values))
                    else:
                        self.enqueue(0x281, bytes([cmd, seq, 0, 2, 0, 0, 0, 0]))
                elif msg.arbitration_id == 0x181:
                    self.enqueue(0x281, bytes([p.CMD_SET_GAINS, d[1], 0, 2, 0, 0, 0, 0]))
                elif msg.arbitration_id in (0x101, 0x4C1):
                    self.enqueue(0x301, struct.pack("<ihh", 0, 0, 18))
                    if self.modern:
                        self.enqueue(0x401, struct.pack("<hhhh", 0, 200, 200, 100))
            def recv(self, timeout=0): return self.rx.pop(0) if self.rx else None
            def shutdown(self): pass
        for modern in (True, False):
            bus = Bus(modern)
            args = argparse.Namespace(interface="virtual", channel="test", bitrate=1000000,
                id=1, pos=0, vel=0, kp=0, kd=0, ff=0, rate=200, listen=False, once=True,
                gui=False, list_can=False, current=.2 if modern else None, inner_loop=None,
                current_state=False, current_config=False, status=False)
            with mock.patch.object(servo_host, "parse_args", return_value=args), \
                 mock.patch.object(servo_host.can_backends, "open_bus", return_value=bus), \
                 contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(servo_host.main(), 0)
            if modern:
                frames = [m for m in bus.sent if m.arbitration_id == 0x4C1]
                self.assertEqual(bytes(frames[0].data), struct.pack("<h6x", 200))
                self.assertEqual(bytes(frames[-1].data), bytes(8))
            else:
                commands = [m.data[0] for m in bus.sent if m.arbitration_id == 0x201]
                self.assertNotIn(p.CMD_GET_CURRENT_CONFIG, commands)
                self.assertNotIn(p.CMD_GET_CURRENT_STATE, commands)


@unittest.skipUnless(HAVE_GUI, "GUI dependencies unavailable")
class GuiFlowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        from PySide6.QtWidgets import QApplication
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        from servo_gui import HostWindow
        class Worker:
            node_id = 1
            ids = p.ids(1)
            def __init__(self): self.sent, self.cyclic = [], False
            def send(self, aid, data): self.sent.append((aid, data))
            def is_cyclic(self): return self.cyclic
            def set_cyclic(self, enabled, rate, aid, payload):
                self.cyclic = enabled
                if enabled:
                    self.cyclic_frame = (aid, payload())
            def stop_current(self):
                self.cyclic = False
                self.send(self.ids["direct_iq"], bytes(8))
            def stop(self): pass
            def join(self, **kwargs): pass
            def set_node_id(self, node): self.node_id, self.ids = node, p.ids(node)
        self.win = HostWindow()
        self.worker = self.win.worker = Worker()
        self.win._timer.stop()
        self.win.scope._timer.stop()

    def tearDown(self):
        self.win.close()

    def reply(self, kind, payload):
        payload["node_id"] = self.worker.node_id
        self.win.rx_q.put((kind, payload))
        self.win._poll_rx()

    def negotiate(self):
        self.win._query_device()
        self.reply("info", p.unpack_device_info(bytes([9, self.win._info_seq, 0, 2, 1, 11, 1, 2])))
        self.reply("status", p.unpack_status(struct.pack("<BHHhB", 2, 0, 2400, 0, 128), True))
        for page, values in [(2, (230, 800, 1)), (1, (7477, 16211, 20000)), (0, (5000, 5000, 500))]:
            seq = self.win._config_pending[page]
            self.reply("current_config", p.unpack_current_config(struct.pack("<BBHHH", page, seq, *values)))

    def ack(self, wrong_seq=False, result=0):
        cmd, seq, _ = self.win._setup_wait
        self.reply("ack", p.unpack_ack(bytes([cmd, (seq + int(wrong_seq)) % 256, result, 2, 0, 0, 0, 0])))

    def test_current_needs_matching_mode_ack(self):
        self.negotiate()
        self.assertTrue(self.win.btn_current_once.isEnabled())
        self.worker.sent.clear()
        self.win.ed_current.setText("2")
        self.win.send_current(False)
        self.assertEqual(len(self.worker.sent), 1)
        self.ack(wrong_seq=True)
        self.assertEqual(len(self.worker.sent), 1)
        self.ack()
        self.assertEqual([a for a, _ in self.worker.sent], [0x201, 0x4C1])
        self.assertEqual(self.worker.sent[-1][1], struct.pack("<h6x", 2000))

    def test_bad_ack_cancels_current_and_node_switch_discards_config(self):
        self.negotiate()
        self.worker.sent.clear()
        self.win.send_current(False)
        self.ack(result=3)
        self.assertFalse(any(a in (0x101, 0x4C1) for a, _ in self.worker.sent))
        self.win._adopt_node_id(2)
        self.assertEqual(self.win._current_config, {})
        self.assertIsNone(self.win._inner_loop)
        self.assertFalse(self.win.btn_current_once.isEnabled())
        stale = p.unpack_current_config(struct.pack("<BBHHH", 0, 1, 5000, 5000, 500))
        stale["node_id"] = 1
        self.win.rx_q.put(("current_config", stale))
        self.win._poll_rx()
        self.assertEqual(self.win._current_config, {})

    def test_legacy_does_not_query_current_extensions(self):
        self.win._query_device()
        self.reply("ack", p.unpack_ack(bytes([9, self.win._info_seq, 1, 2, 0, 0, 0, 0])))
        self.reply("status", p.unpack_status(struct.pack("<BHHhB", 2, 0, 2400, 0, 0)))
        self.assertIsNone(self.win._inner_loop)
        self.assertFalse(self.win.btn_current_once.isEnabled())
        self.assertEqual([d[0] for _, d in self.worker.sent], [p.CMD_GET_DEVICE_INFO, p.CMD_GET_STATUS])

    def test_stop_and_disconnect_zero_direct_current(self):
        self.negotiate()
        self.win.ed_current.setText("1")
        self.win.send_current(True)
        self.ack()
        self.assertTrue(self.win._direct_current_active)
        self.win.ed_current.setText("-0.125")
        self.win.send_current(True)
        self.assertEqual(self.worker.cyclic_frame, (0x4C1, struct.pack("<h6x", -125)))
        self.win.stop_cyclic()
        self.assertEqual(self.worker.sent[-1], (0x4C1, bytes(8)))
        self.assertFalse(self.win._direct_current_active)
        self.win.ed_current.setText("1")
        self.win.send_current(False)
        self.ack()
        self.win.disconnect_bus()
        self.assertEqual(self.worker.sent[-1], (0x4C1, bytes(8)))
        self.assertIsNone(self.win.worker)

    def test_inner_switch_stops_current_before_switch_and_timeout_cancels_setup(self):
        import time
        self.negotiate()
        self.win.ed_current.setText("1")
        self.win.send_current(True)
        self.ack()
        self.worker.sent.clear()
        self.win.cmb_inner.setCurrentIndex(0)
        self.win.send_inner_loop()
        self.assertEqual(self.worker.sent[0], (0x4C1, bytes(8)))
        self.assertEqual(self.worker.sent[1][1][0], p.CMD_SET_INNER_LOOP)
        self.assertFalse(self.worker.is_cyclic())
        self.ack()
        self.assertIsNone(self.win._inner_loop)
        self.assertEqual(self.win.ed_m_ff.text(), "0")
        self.negotiate()
        self.worker.sent.clear()
        self.win.send_current(False)
        cmd, seq, _ = self.win._setup_wait
        self.win._setup_wait = (cmd, seq, time.monotonic() - 1)
        self.win._poll_rx()
        self.reply("ack", p.unpack_ack(bytes([cmd, seq, 0, 2, 0, 0, 0, 0])))
        self.assertFalse(any(a in (0x101, 0x4C1) for a, _ in self.worker.sent))

    def test_current_query_batches_and_retries_only_missing_page(self):
        import time
        self.negotiate()
        self.worker.sent.clear()
        self.win.query_current()
        self.assertEqual([d[0] for _, d in self.worker.sent], [p.CMD_GET_CURRENT_CONFIG] * 3)
        seq0 = self.win._config_pending[0]
        missing_seq = self.win._config_pending[1]
        self.reply("current_config", p.unpack_current_config(struct.pack("<BBHHH", 0, seq0, 5000, 4500, 300)))
        self.assertEqual(len(self.worker.sent), 3)
        self.win._config_deadline = time.monotonic() - 1
        self.win._poll_rx()
        self.assertEqual(len(self.worker.sent), 5)
        self.assertEqual({d[2] for _, d in self.worker.sent[-2:]}, {1, 2})
        retry_seq = self.win._config_pending[1]
        self.assertNotEqual(retry_seq, missing_seq)
        # An old reply cannot complete a newly issued retry.
        self.reply("current_config", p.unpack_current_config(struct.pack("<BBHHH", 1, missing_seq, 4486, 9726, 20000)))
        self.assertIn(1, self.win._config_pending)
        self.reply("current_config", p.unpack_current_config(struct.pack("<BBHHH", 1, retry_seq, 4486, 9726, 20000)))
        self.reply("current_config", p.unpack_current_config(struct.pack("<BBHHH", 2, self.win._config_pending[2], 230, 800, 1)))
        self.assertEqual([d[0] for _, d in self.worker.sent[-2:]], [p.CMD_GET_STATUS, p.CMD_GET_CURRENT_STATE])
        self.assertFalse(self.win._config_pending)
        self.assertTrue(self.win.btn_current_once.isEnabled())

    def test_config_retry_is_bounded_and_refresh_recovers(self):
        import time
        self.negotiate()
        self.win.query_current()
        self.win._config_deadline = time.monotonic() - 1
        self.win._poll_rx()
        late_seq = self.win._config_pending[0]
        self.win._config_deadline = time.monotonic() - 1
        self.win._poll_rx()
        self.assertEqual(self.win._config_pending, {})
        self.assertEqual(self.win._current_config, {})
        self.assertTrue(self.win.btn_current_read.isEnabled())
        self.assertFalse(self.win.btn_current_once.isEnabled())
        self.assertIn("超时", self.win.lbl_current_config.text())
        self.reply("current_config", p.unpack_current_config(struct.pack("<BBHHH", 0, late_seq, 5000, 4500, 300)))
        self.assertEqual(self.win._current_config, {})
        self.worker.sent.clear()
        self.win.query_current()
        self.assertEqual(len(self.worker.sent), 3)
        self.assertEqual(self.win._config_retries, 0)
        self.assertEqual(set(self.win._config_pending), {0, 1, 2})


if __name__ == "__main__":
    unittest.main()
