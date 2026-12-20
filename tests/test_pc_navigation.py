"""Offline feedback loop using the real PC parser and waypoint engine."""

import importlib.util
import csv
import math
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
from threading import Event, Thread
import unittest
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "26工创赛"))

from rescue_view.control import Command, crc16_modbus
from rescue_view.cruise import CruiseEngine
from rescue_view.point_control import PointControl
from rescue_view.serial_navigation import BAUD, NAV_COMMAND, NAV_STATE, SerialNavigation, StateStream, select_port
from rescue_view.stats import Stats
from rescue_view.track_writer import FIELDS, TrackWriter


def state_frame(x=0, y=0, yaw=0, forward=0, right=0, rate=0, *, session=0, epoch=0, stamp=1000, flags=3):
    payload = NAV_STATE.pack(7, round(x * 1000), round(y * 1000), round(math.degrees(yaw) * 100),
                             round(forward * 1000), round(right * 1000), round(rate * 1000),
                             12000, session, epoch, stamp, 201, 0, flags, 0)
    body = bytes((0x13, len(payload))) + payload
    return b"\xaa\x55" + body + struct.pack("<H", crc16_modbus(body))


class Wire:
    port = "simulation"

    def __init__(self):
        self.sent = []

    def write(self, frame):
        assert frame[2:4] == b"\x12\x18" and len(frame) == 30
        assert crc16_modbus(frame[2:-2]) == int.from_bytes(frame[-2:], "little")
        fields = NAV_COMMAND.unpack(frame[4:-2])
        self.sent.append(fields)
        return len(frame)

    def close(self):
        pass


class HostResources(unittest.TestCase):
    def test_serial_stop_can_write_while_reader_waits(self):
        waiting, cancel, written = Event(), Event(), Event()

        class BlockingWire(Wire):
            in_waiting = 0

            def read(self, size):
                assert size == 1
                waiting.set()
                cancel.wait(2)
                return b""

            def cancel_read(self):
                cancel.set()

            def write(self, frame):
                count = super().write(frame)
                written.set()
                return count

        wire = BlockingWire()
        link = SerialNavigation(wire)
        link.start()
        try:
            self.assertTrue(waiting.wait(1))
            sender = Thread(target=link.send, args=(Command(apply_actuators=False),), daemon=True)
            sender.start()
            self.assertTrue(written.wait(.5), "STOP blocked by an idle serial read")
            sender.join(.5)
            self.assertFalse(cancel.is_set())
            self.assertEqual(wire.sent[0][8], 0)
        finally:
            link.close()
        self.assertTrue(cancel.is_set())
        self.assertFalse(link.is_alive())

    def test_trajectory_stalled_disk_preserves_event_and_bounds_queue(self):
        row = dict.fromkeys(FIELDS, 0) | {"event": ""}
        with TemporaryDirectory() as directory:
            stats = Stats()
            track = TrackWriter(directory, stats)
            entered, release = Event(), Event()
            written = Path(directory) / "trajectory_first.csv"
            open_file = Path.open

            def slow_open(path, *args, **kwargs):
                if path == written:
                    entered.set()
                    if not release.wait(2):
                        raise OSError("simulated disk timeout")
                return open_file(path, *args, **kwargs)

            with patch.object(Path, "open", slow_open):
                try:
                    self.assertTrue(track.submit("first", row | {"event": "start"}))
                    self.assertTrue(entered.wait(1))
                    rejected = sum(not track.submit("first", row) for _ in range(100))
                    self.assertGreater(rejected, 0)
                    self.assertEqual(stats.get("track_errors"), rejected)
                    self.assertTrue(track.submit("first", row | {"event": "finish"}))
                    self.assertTrue(track.submit("second", row | {"event": "start"}))
                    self.assertFalse(release.is_set())
                finally:
                    release.set()
                    track.close()
            with written.open(encoding="utf-8", newline="") as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(len(rows), 102 - rejected)
            self.assertEqual((rows[0]["event"], rows[-1]["event"]), ("start", "finish"))
            with (Path(directory) / "trajectory_second.csv").open(encoding="utf-8", newline="") as handle:
                self.assertEqual([r["event"] for r in csv.DictReader(handle)], ["start"])


class DirectNavigation(unittest.TestCase):
    def setUp(self):
        self.wire = Wire()
        stats = Stats()
        self.link = SerialNavigation(self.wire)
        self.engine = CruiseEngine({"motion_mode": "continuous"}, stats, self.link)
        self.engine.set_control(True)
        self.now = 1.0
        self.clock = patch('time.monotonic', side_effect=lambda: self.now)
        self.clock.start()
        self.addCleanup(self.clock.stop)

    def report(self, frame):
        samples = list(self.link._stream.feed(frame[:15]))
        self.assertFalse(samples)
        for sample in self.link._stream.feed(frame[15:]):
            self.link._observe(sample, self.now)

    def set_anchor(self, x=.55, y=.65, heading=90, raw_yaw=0):
        self.report(state_frame(yaw=raw_yaw))
        self.assertTrue(self.engine.set_start_pose(x, y, heading)[0])
        self.assertFalse(self.link.latest()[1])
        self.token = self.wire.sent[-1][8]
        self.assertEqual(self.wire.sent[-1][11], 1)
        self.now += .02
        self.report(state_frame(yaw=raw_yaw, session=self.token, stamp=1020))
        self.assertTrue(self.link.latest()[1])

    def test_single_waypoint_requires_direction_and_lost_link_never_resumes(self):
        self.assertTrue(self.engine.load([{"x": 1.0, "y": .65}])[0])
        self.assertFalse(self.engine.start_task()[0])
        self.set_anchor()
        self.assertTrue(self.engine.start_task()[0])
        self.now += .04
        cmd = self.engine._step()
        self.link.send(cmd)
        self.assertEqual(cmd.v_y, 0)
        self.assertGreater(cmd.v_x, 0)
        self.assertEqual(self.wire.sent[-1][10], 1020)
        self.now += .075
        self.link.send(self.engine._step())
        self.assertEqual(self.wire.sent[-1][1:5], (0, 0, 0, 0))
        self.assertEqual(self.engine.status()["state"], "aborted")
        self.report(state_frame(session=self.token, stamp=1140))
        self.assertFalse(self.link.latest()[1])
        self.assertFalse(self.engine.start_task()[0])

    def test_pose_reset_wrap_and_direction_transform(self):
        self.set_anchor(heading=-90, raw_yaw=math.radians(179))
        self.now += .02
        self.report(state_frame(x=.4, yaw=math.radians(-179), session=self.token, stamp=1040))
        p, valid, _ = self.link.latest()
        self.assertTrue(valid)
        self.assertAlmostEqual(math.degrees(p["yaw"]), -88)
        self.assertAlmostEqual(p["y"], .65 + .4 * math.sin(math.radians(91)))
        self.now += .02
        self.report(state_frame(session=self.token, stamp=1060, epoch=1))
        self.assertFalse(self.link.latest()[1])
        self.link.send(Command(100, feedback_stamp=1040))
        self.assertEqual(self.wire.sent[-1][1:5], (0, 0, 0, 0))

    def test_stale_control_sample_is_not_replaced_with_new_stamp(self):
        self.set_anchor()
        for stamp in (1040, 1060, 1080, 1100):
            self.now += .02
            self.report(state_frame(session=self.token, stamp=stamp))
        self.link.send(Command(100, feedback_stamp=1020))
        self.assertEqual(self.wire.sent[-1][1:5], (0, 0, 0, 0))
        self.assertFalse(self.link.latest()[1])

    def test_three_waypoints_with_asymmetric_velocity_and_yaw_disturbance(self):
        # First-order response, lateral undertracking and wheel-induced rotation.
        targets = [(.55, 1.25), (1.10, 1.25), (.80, .95)]
        self.set_anchor()
        self.assertTrue(self.engine.load([dict(zip(("x", "y"), p)) for p in targets])[0])
        self.assertTrue(self.engine.start_task()[0])
        x = y = yaw = forward = right = rate = 0.0
        max_error = 0.0
        reached = []
        stamp = 1020
        for _ in range(1200):
            command = self.engine._step()
            self.link.send(command)
            _, mode, goal_forward, goal_right, goal_yaw, *_ = self.wire.sent[-1]
            self.assertEqual(self.wire.sent[-1][11], 0)
            if len(reached) < self.engine.passed:
                pose = self.link.latest()[0]
                target = targets[len(reached)]
                reached.append(math.hypot(target[0] - pose["x"], target[1] - pose["y"]))
            if self.engine.state != "cruising":
                break
            forward += .36 * (goal_forward * .91 / 1000 - forward)
            right += .36 * (goal_right * .83 / 1000 - right)
            rate += .32 * ((goal_yaw * .9 / 1000 + .55 * right) - rate)
            self.assertEqual(mode, int(bool(goal_forward or goal_right or goal_yaw)))
            yaw += rate * .04
            x += (math.cos(yaw) * forward + math.sin(yaw) * right) * .04
            y += (math.sin(yaw) * forward - math.cos(yaw) * right) * .04
            max_error = max(max_error, abs(yaw))
            stamp += 40
            self.now += .04
            self.report(state_frame(x, y, yaw, forward, right, rate, session=self.token, stamp=stamp, flags=1))
        self.assertEqual(self.engine.state, "finished")
        self.assertEqual(len(reached), 3)
        self.assertLessEqual(max(reached), PointControl.ARRIVE_M)
        self.assertLess(math.degrees(max_error), 2.5)
        print(f"Simulation: max arrival error {1000*max(reached):.1f} mm, max yaw {math.degrees(max_error):.2f} deg")

    def test_waypoint_turn_after_translation_and_keep_new_heading(self):
        self.set_anchor(heading=0)
        targets = [{"x": .83, "y": .65, "yaw_deg": 120}, {"x": .65, "y": .97}]
        self.assertTrue(self.engine.load(targets)[0])
        self.assertTrue(self.engine.start_task()[0])
        x = y = yaw = forward = right = rate = 0.0
        stamp = 1020
        saw_turn = saw_next_leg = checked_heading = False
        pause_frames = 0
        for _ in range(700):
            cmd = self.engine._step()
            self.link.send(cmd)
            pose = self.link.latest()[0]
            if self.engine.phase == "turn_at_point" and cmd.omega:
                self.assertLessEqual(math.hypot(pose["x"] - .83, pose["y"] - .65), .02)
                self.assertEqual((cmd.v_y, cmd.v_x), (0, 0))
                self.assertLessEqual(abs(cmd.omega), 320)
                if not saw_turn:
                    saw_turn = True
                    self.assertTrue(self.engine.pause_task()[0])
                    cmd = Command(apply_actuators=False)
                    pause_frames = 10
            if pause_frames:
                self.assertEqual((cmd.v_y, cmd.v_x, cmd.omega), (0, 0, 0))
                pause_frames -= 1
                if not pause_frames:
                    self.assertTrue(self.engine.start_task()[0])
            if self.engine.passed == 1 and not checked_heading:
                self.assertAlmostEqual(math.degrees(pose["yaw"]), 120, delta=1.25)
                checked_heading = True
            if self.engine.passed == 1 and (cmd.v_y or cmd.v_x):
                saw_next_leg = True
                self.assertAlmostEqual(math.degrees(pose["yaw"]), 120, delta=2.0)
            if self.engine.state != "cruising" and self.engine.state != "paused":
                break
            forward += .36 * (.91 * cmd.v_y / 1000 - forward)
            right += .36 * (.83 * cmd.v_x / 1000 - right)
            rate += .32 * (.9 * cmd.omega / 1000 + .55 * right - rate)
            yaw += rate * .04
            x += (math.cos(yaw) * forward + math.sin(yaw) * right) * .04
            y += (math.sin(yaw) * forward - math.cos(yaw) * right) * .04
            stamp += 40
            self.now += .04
            raw_yaw = math.remainder(yaw, math.tau)
            self.report(state_frame(x, y, raw_yaw, forward, right, rate, session=self.token, stamp=stamp, flags=1))
        self.assertEqual(self.engine.state, "finished")
        self.assertTrue(saw_turn and checked_heading and saw_next_leg)
        self.assertEqual(self.engine.passed, 2)

    def test_turn_in_place_uses_short_arc_and_stops_on_displacement(self):
        self.set_anchor(heading=179)
        self.assertTrue(self.engine.load([{"x": .55, "y": .65, "yaw_deg": -90}])[0])
        self.assertTrue(self.engine.start_task()[0])
        stamp = 1020
        for _ in range(12):
            stamp += 40
            self.now += .04
            self.report(state_frame(session=self.token, stamp=stamp))
            cmd = self.engine._step()
        self.assertEqual(self.engine.phase, "turn_at_point")
        self.assertEqual((cmd.v_y, cmd.v_x), (0, 0))
        self.assertGreater(cmd.omega, 0)  # +91° across ±180°, instead of −269°.
        self.now += .04
        self.report(state_frame(x=.05, session=self.token, stamp=stamp + 40))
        self.link.send(self.engine._step())
        self.assertEqual(self.engine.state, "aborted")
        self.assertFalse(self.link.latest()[1])
        self.assertEqual(self.wire.sent[-1][1:5], (0, 0, 0, 0))

    @unittest.skipUnless(importlib.util.find_spec("flask") and importlib.util.find_spec("requests"),
                         "Flask and requests required for route checks")
    def test_browser_api_rejects_start_without_anchor_and_reset_revokes(self):
        from rescue_view.frames import FrameStore
        from rescue_view.server import BridgeApp

        app = BridgeApp({"pi_base": "http://unused"}, FrameStore(), Stats(), self.engine).create_app()
        with app.test_client() as client:
            self.assertEqual(client.get("/planner").status_code, 200)
            for bad in (181, "90", True):
                self.assertFalse(client.post("/api/cruise/load", json={"waypoints": [
                    {"x": 1, "y": 1, "yaw_deg": bad}]}).json["ok"])
            self.assertTrue(client.post("/api/cruise/load", json={"waypoints": [{"x": 1, "y": 1}]}).json["ok"])
            self.assertFalse(client.post("/api/cruise/start", json={}).json["ok"])
            self.assertEqual(client.post("/api/cruise/start", json={}, headers={"Origin": "http://other"}).status_code, 403)
            self.assertEqual(client.post("/api/cruise/start_pose", json={"x": .55, "y": .65}).status_code, 400)
            self.report(state_frame())
            self.assertTrue(client.post("/api/cruise/start_pose", json={"x": .55, "y": .65, "yaw_deg": 90}).json["ok"])
            self.now += .02
            self.report(state_frame(session=self.wire.sent[-1][8], stamp=1020))
            self.assertTrue(client.get("/api/state").json["pose_valid"])
            anchor = client.get("/api/cruise/status").json["serial_navigation"]["anchor_pose"]
            self.assertEqual(anchor, {"x": .55, "y": .65, "yaw_deg": 90})
            self.assertTrue(client.post("/api/cruise/start", json={}).json["ok"])
            self.assertTrue(client.post("/api/cruise/reset", json={}).json["ok"])
            self.assertFalse(client.get("/api/state").json["pose_valid"])


class NavigationUnits(unittest.TestCase):
    def test_crc_recovery_and_reserved_legacy_packet(self):
        good = state_frame(stamp=55)
        bad = good[:-1] + bytes([good[-1] ^ 1])
        legacy = bytes.fromhex("AA5511150296000000220B00006CEEFFFF6400ECFFCEFFE02E2AF5")
        stream = StateStream()
        self.assertFalse(list(stream.feed(b"noise\xaa")))
        states = list(stream.feed(bad + legacy + good))
        self.assertEqual([s.stamp for s in states], [55])
        self.assertEqual(stream.crc_errors, 1)
        self.assertEqual(stream.legacy_frames, 1)

    def test_preview_opens_engine_without_serial_and_keeps_start_disabled(self):
        with patch.dict(sys.modules, {"serial": None}):
            link = SerialNavigation.connect("preview")
        engine = CruiseEngine({}, Stats(), link)
        engine.set_control(True)
        self.assertFalse(engine.status()["serial_navigation"]["connected"])
        self.assertIn("离线预览", engine.status()["serial_navigation"]["reason"])
        self.assertTrue(engine.load([{"x": 1, "y": 1}])[0])
        self.assertFalse(engine.start_task()[0])
        link.send(Command(v_y=100))
        self.assertEqual(link.sent, 0)
        engine.stop()

    @unittest.skipUnless(importlib.util.find_spec("serial"), "pyserial required for port-error checks")
    def test_missing_or_busy_serial_keeps_preview_available(self):
        with patch("serial.tools.list_ports.comports", return_value=[]):
            missing = SerialNavigation.connect("auto")
            self.assertFalse(missing.status()["connected"])
            self.assertIn("无法唯一识别", missing.status()["reason"])
        with patch("serial.tools.list_ports.comports", return_value=[]), \
             patch("serial.Serial", side_effect=OSError("port busy")):
            busy = SerialNavigation.connect("COM7")
            self.assertFalse(busy.status()["connected"])
            self.assertIn("port busy", busy.status()["reason"])

    def test_heading_preempts_translation_and_arrival_requires_distinct_samples(self):
        controller = PointControl()
        for yaw in (-5, -2):
            v, right, omega, settled = controller.step(0, .5, math.radians(yaw), 0, 0, 0, 1000, 120, .04)
            self.assertEqual((v, right, settled), (0, 0, False))
            self.assertGreater(omega, 0)
        self.assertLess(controller.step(0, .5, 0, 0, 0, 0, 1040, 120, .04)[1], 0)
        for stamp in (1000, 1000, 1299):
            self.assertFalse(controller.step(.005, 0, 0, 0, 0, 0, stamp, 120, .04)[3])
        self.assertTrue(controller.step(.005, 0, 0, 0, 0, 0, 1300, 120, .04)[3])

    def test_port_selection_prefers_usb_and_requires_explicit_vcp(self):
        vcp = SimpleNamespace(device="COM5", description="ST-Link VCP", manufacturer="ST", vid=0x0483)
        usb = SimpleNamespace(device="COM7", description="USB serial", manufacturer="WCH", vid=0x1A86)
        self.assertEqual(select_port("auto", [vcp, usb]), "COM7")
        self.assertEqual(select_port("COM5", [vcp]), "COM5")
        with self.assertRaises(ValueError):
            select_port("auto", [vcp])
        self.assertEqual(BAUD, 921600)


if __name__ == "__main__":
    unittest.main(verbosity=2)
