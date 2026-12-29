"""단위 시험 — 합성 스캔 · 가짜 장치만 쓴다.

    python3 tests/test_lidar_avoid.py        # NumPy만 있으면 됨 (OpenCV가 있으면 카메라 시험도)
"""
import itertools
import math
import os
import re
import sys
import threading
import time
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
import lidar_avoid as la  # noqa: E402
import run_lidar_mission as rm  # noqa: E402
import simulate as sim  # noqa: E402

try:
    import cv2
    import lane_camera as lc
except ImportError:
    cv2 = None

CFG = la.Config()
SKETCH_2024 = os.path.join(ROOT, "..", "WKU_ik", "WKU_ik", "mission",
                           "mission_stop_line222", "mission_stop_line222.ino")


def text(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


def box(x0, x1, y0, y1, step=40.0):
    """차선 좌표의 점 뭉치."""
    xs, ys = np.arange(x0, x1, step), np.arange(y0, y1, step)
    return np.array([(x, y) for x in xs for y in ys])


class Protocol(unittest.TestCase):
    def test_letters_match_2024_sketch(self):
        src = text(SKETCH_2024)
        direc = dict(re.findall(r"message == '([a-i])'\) direc = (\d+)", src))
        self.assertEqual([int(direc[c]) for c in la.LETTERS], list(range(1, 18, 2)))
        self.assertIn("int middle = 120;", src)
        # check_direc의 구간 안에 문자마다의 목표 값이 들어 있는가 (양 끝 'a'는 열린 구간)
        for k, off in zip(range(3, 18, 2), la.POT_OFFSET[1:]):
            m = re.search(r"a > middle([+-]?\d*) and a <= middle([+-]?\d*)\) direction_state = %d;" % k, src)
            lo, hi = (int(g or 0) for g in m.groups())
            self.assertTrue(lo < off <= hi, (k, off))

    def test_new_sketch_uses_same_offsets(self):
        src = text(os.path.join(ROOT, "lidar_drive", "lidar_drive.ino"))
        vals = re.search(r"OFFSET\[9\] = \{([^}]*)\}", src).group(1)
        self.assertEqual([int(v) for v in vals.split(",")], [int(v) for v in la.POT_OFFSET])


class Geometry(unittest.TestCase):
    def test_angle_convention(self):
        xy = la.scan_to_xy([[180, 1000], [270, 1000], [90, 1000]])
        np.testing.assert_allclose(xy, [[1000, 0], [0, -1000], [0, 1000]], atol=1e-6)

    def test_blind_and_range(self):
        self.assertEqual(len(la.scan_to_xy([[10, 900], [349, 900], [180, 90], [180, 7000]])), 0)

    def test_to_lane_rotates_left(self):
        P = la.to_lane(np.array([[1000.0, 0.0]]), 100.0, math.radians(30))
        np.testing.assert_allclose(P, [[866.025, 600.0]], atol=1e-2)

    def test_stop_check_covers_the_whole_body(self):
        side = box(500, 900, 330, 400)                      # 왼쪽 옆, 앞머리 뒤쪽까지
        P, t = side - (CFG.lidar_x, 0), la.LaneTracker(CFG)
        left = la.steer_angle(la.POT_OFFSET[0], CFG)
        self.assertTrue(la.path_blocked(P, t, left, CFG))
        self.assertFalse(la.path_blocked(P, t, 0.0, CFG))   # 곧게 가면 지나간다

    def test_steer_letter_sign(self):
        self.assertEqual(la.steer_letter(0, 0, 400, CFG), "e")
        self.assertGreater(la.steer_letter(300, 0, 400, CFG), "e")     # 왼쪽에 있으면 오른쪽으로
        self.assertLess(la.steer_letter(-300, 0, 400, CFG), "e")


class Decision(unittest.TestCase):
    AHEAD = box(1500, 1700, -290, 290)

    def test_keep_when_clear(self):
        self.assertEqual(la.choose_lane(np.empty((0, 2)), la.HOME, CFG), la.HOME)
        self.assertEqual(la.choose_lane(self.AHEAD + (2000, 0), la.HOME, CFG), la.HOME)

    def test_change_when_blocked(self):
        self.assertEqual(la.choose_lane(self.AHEAD, la.HOME, CFG), la.INNER)

    def test_no_change_when_side_is_occupied(self):
        side = box(-600, 300, la.LANE_W - 290, la.LANE_W + 290)
        self.assertEqual(la.choose_lane(np.vstack([self.AHEAD, side]), la.HOME, CFG), la.HOME)

    def test_no_change_when_side_car_is_off_centre(self):
        side = box(-600, 300, la.LANE_W - 290 - 135, la.LANE_W + 290 - 135)      # 중앙선에 닿음
        self.assertEqual(la.choose_lane(np.vstack([self.AHEAD, side]), la.HOME, CFG), la.HOME)
        self.assertEqual(la.choose_lane(box(-600, 300, -155, 425), la.INNER, CFG), la.INNER)

    def test_return_only_after_passing(self):
        near = box(-1000, -100, -290, 290)
        self.assertEqual(la.choose_lane(near, la.INNER, CFG), la.INNER)
        self.assertEqual(la.choose_lane(near - (1100, 0), la.INNER, CFG), la.HOME)
        tail = -(CFG.lidar_x + CFG.rear)                    # 차 뒤 끝
        just = box(tail - 700, tail - 60, -290, 290)        # 막 지나친 장애물
        self.assertEqual(la.choose_lane(just, la.INNER, CFG), la.INNER)

    def test_single_ghost_point_is_ignored(self):
        self.assertEqual(la.choose_lane(np.array([[900.0, 0.0]]), la.HOME, CFG), la.HOME)

    def test_map_remembers_hidden_points_only(self):
        m = la.ObstacleMap()
        m.update(np.array([[-100.0, 0.0], [500.0, 0.0]]), la.LANE_W, 0.0)
        m.move(900.0)                    # (-1000, 0)은 뒤쪽 가린 곳, (-400, 0)은 보이는 곳
        m.update(np.empty((0, 2)), la.LANE_W, 0.0)
        np.testing.assert_allclose(m.P, [[-1000.0, 0.0]])


class ClosedLoop(unittest.TestCase):
    """차의 실제 속도 · 핸들 속도 · 직진 위치가 설정과 달라도 지나가는가."""

    def check(self, r):
        self.assertTrue(r["done"])
        self.assertGreater(min(r["gaps"]), 100.0)
        self.assertGreater(r["edge"], 0.0)
        self.assertEqual((len(r["events"]), r["lane"], r["stops"]), (2, la.HOME, 0))

    def test_nine_layouts(self):
        errs = [(1, 1, 0), (.8, .6, 1.5), (1.2, 1.4, -1.5), (.8, 1.4, -1.5), (1.2, .6, 1.5)]
        for i, (x2, x3) in enumerate((a, b) for a in sim.X2S for b in sim.X3S):
            ks, kr, tr = errs[i % len(errs)]
            for feedback in (True, False):
                with self.subTest(x2=x2, x3=x3, err=(ks, kr, tr), feedback=feedback):
                    self.check(sim.run(x2, x3, i, ks, kr, tr, feedback=feedback))

    def test_obstacles_off_centre(self):
        for i, (x2, x3) in enumerate(((6000.0, 13000.0), (7000.0, 14000.0), (8000.0, 15000.0))):
            for shift in (-100.0, 100.0, 135.0):          # 135 mm면 차체가 중앙선에 닿는다
                with self.subTest(x2=x2, shift=shift):
                    r = sim.run(x2, x3, i, shift=shift)
                    self.assertTrue(r["done"])
                    self.assertGreater(min(r["gaps"]), 50.0)
                    self.assertGreater(r["edge"], 0.0)
                    self.assertEqual(len(r["events"]), 2)

    def test_speed_is_measured(self):
        for k in (0.8, 1.2):
            av = la.LidarAvoider()
            sim.run(k_speed=k, avoider=av)
            self.assertAlmostEqual(av.track.v / (CFG.speed * k), 1.0, delta=0.06)

    def test_both_lanes_blocked_stops_without_contact(self):
        r = sim.run(cars=[(3000.0, la.HOME), (3000.0, la.INNER)], t_max=20.0)
        self.assertFalse(r["done"])
        self.assertGreater(min(r["gaps"]), 100.0)
        self.assertFalse(r["trace"][-1][5])
        self.assertEqual(r["events"], [])

    def test_stops_when_lidar_is_lost(self):
        av, lane = la.LidarAvoider(), (0.0, 0.0)
        scan = np.array([[a, 5000.0] for a in range(60, 300)], float)
        self.assertTrue(av.step(scan, lane, 0.1).go)
        go = [av.step(None, lane, 0.1).go for _ in range(5)]
        self.assertEqual(go, [True, True, True, False, False])
        self.assertTrue(av.step(scan, lane, 0.1).go)

    def test_learns_steering_offset(self):
        t = la.LaneTracker(CFG)
        for k in range(20):                              # 'e'인데도 왼쪽으로 돌아가는 차
            t.predict("e", True, 0.1, 4.0)
            t.correct(0.0, math.radians(0.4 * k))
        self.assertGreater(t.trim, math.radians(0.5))

    def test_waits_until_a_lane_is_seen(self):
        av = la.LidarAvoider()
        scan = np.array([[a, 5000.0] for a in range(60, 300)], float)
        self.assertFalse(av.step(scan, None, 0.1).go)
        self.assertTrue(av.step(scan, (0.0, 0.0), 0.1).go)

    def test_one_false_block_does_not_change_lane(self):
        av, lane = la.LidarAvoider(), (0.0, 0.0)
        clear = np.array([[a, 5000.0] for a in range(60, 300)], float)
        block = np.array([[a, 1700.0] for a in range(172, 189)], float)
        for scan in (clear, np.vstack([clear, block]), clear, clear):
            self.assertEqual(av.step(scan, lane, 0.1).lane, la.HOME)

    def test_same_seed_same_run(self):
        self.assertEqual(sim.run(seed=3)["trace"][-1], sim.run(seed=3)["trace"][-1])


class FakeSerial:
    def __init__(self, reply=b""):
        self.sent, self.reply = b"", reply

    in_waiting = property(lambda self: len(self.reply))

    def write(self, b):
        self.sent += b

    def read(self, n):
        out, self.reply = self.reply[:n], self.reply[n:]
        return out


class Runner(unittest.TestCase):
    SCAN = np.array([[a, 5000.0] for a in range(60, 300)], float)

    def drive(self, scans, frames=lambda: "img", comm=None, dt=0.1, avoider=None, clock=None):
        comm, t = comm or FakeSerial(), iter(np.arange(0, 100, dt))
        self.lines = []
        try:
            rm.drive(scans, frames, comm, lambda f: (0.0, 0.0), avoider or la.LidarAvoider(),
                     clock=clock or (lambda: next(t)), out=self.lines.append)
        finally:
            self.sent = comm.sent.decode()

    def test_start_drive_stop(self):
        self.drive([self.SCAN] * 3)
        self.assertEqual(self.sent, "j2" + "ek" * 3 + "1")
        self.assertEqual(len(self.lines), 1)         # 바뀐 것이 없으면 한 줄만

    def test_quit_key_sends_stop(self):
        def frames():
            raise rm.Quit
        self.drive([self.SCAN] * 3, frames=frames)
        self.assertEqual(self.sent, "j21")

    def test_wall_ahead_sends_stop_letter(self):
        wall = np.array([[a, 450.0] for a in range(150, 211)], float)
        self.drive([self.SCAN, wall, wall])
        self.assertRegex(self.sent, "^j2ek[a-i]j[a-i]j1$")

    def test_lost_camera_stops_the_car(self):
        shots = iter(["img"] * 3 + [None] * 20)
        self.drive([self.SCAN] * 20, frames=lambda: next(shots))
        self.assertEqual(re.sub("[a-i]", "", self.sent[2:-1]), "k" * 17 + "j" * 3)

    def test_pot_value_reaches_the_tracker(self):
        av = la.LidarAvoider()
        self.drive([self.SCAN] * 2, comm=FakeSerial(b"P13\n"), avoider=av)
        self.assertGreater(av.track.psi, 0.0)        # 왼쪽으로 돌아간 핸들을 셈에 넣는다

    def test_two_scans_in_one_clock_tick(self):
        car = np.array([[a, 3000.0 / math.cos(math.radians(a - 180))] for a in range(175, 186)])
        scan, t = np.vstack([self.SCAN, car]), itertools.chain([k / 10 for k in range(20)], [1.9] * 9)
        self.drive([scan] * 25, clock=lambda: next(t))
        self.assertTrue(self.sent.endswith("1"))

    def test_broken_scan_is_retried(self):
        n, log = itertools.count(), []

        def start():
            yield next(n)
            raise ValueError
        got = list(itertools.islice(rm.steady(start, lambda: log.append("reset"), ValueError), 4))
        self.assertEqual((got, len(log)), ([0, 1, 2, 3], 3))

        def dead():
            raise ValueError
            yield
        with self.assertRaises(ValueError):
            list(rm.steady(dead, lambda: None, ValueError))

    def test_sensor_error_still_sends_stop(self):
        def broken():
            yield self.SCAN
            raise RuntimeError("lidar")
        with self.assertRaises(RuntimeError):
            self.drive(broken())
        self.assertTrue(self.sent.endswith("1"))

    def test_silent_lidar_stops_the_car(self):
        gate = threading.Event()

        def silent():
            yield self.SCAN
            gate.wait(5.0)                           # 끊긴 채 아무것도 오지 않음
        scans = rm.live(silent(), wait=0.02)
        self.drive(itertools.islice(scans, 5), dt=0.2)
        gate.set()
        scans.close()
        self.assertEqual(self.sent, "j2" + "ek" * 2 + "ej" * 3 + "1")

    def test_live_passes_reader_error_on(self):
        def broken():
            yield self.SCAN
            raise RuntimeError("port")
        with self.assertRaises(RuntimeError):
            for _ in rm.live(broken(), wait=1.0):
                time.sleep(0.01)

    def test_read_pot(self):
        buf, comm = bytearray(), FakeSerial(b"P3\r\nP-7\r\nP1")
        self.assertEqual(rm.read_pot(comm, buf), -7.0)
        comm.reply = b"2\r\nPx\r\n"
        self.assertEqual(rm.read_pot(comm, buf), 12.0)
        self.assertIsNone(rm.read_pot(comm, buf))


@unittest.skipIf(cv2 is None, "OpenCV 없음")
class CameraPose(unittest.TestCase):
    @staticmethod
    def render(y, psi, cam):
        """차선 3개(흰 선 50 mm, 가운데는 점선)를 바닥에 그린 합성 영상."""
        W, H, k = 960, 720, 2
        v, u = np.mgrid[0:H, 0:W].astype(float)
        u, v = (u / k - 240) / cam.f, (v / k - 180) / cam.f
        c, s = math.cos(cam.pitch), math.sin(cam.pitch)
        with np.errstate(divide="ignore", invalid="ignore"):
            t = cam.height / (v * c + s)
        ok = (v * c + s > 1e-6) & (t < 9000)
        X, L = cam.x + (c - v * s) * t, -u * t
        Y, D = y + X * math.sin(psi) + L * math.cos(psi), X * math.cos(psi) - L * math.sin(psi)
        img = np.full((H, W, 3), 70.0)
        for line, dashed in ((-425, False), (425, True), (1275, False)):
            img[ok & (np.abs(Y - line) < 25) & (not dashed or (D % 1000 < 600))] = 235
        img += np.random.default_rng(0).normal(0, 6, img.shape)
        return np.clip(img, 0, 255).astype(np.uint8)

    def test_pose_error(self):
        cam = lc.Camera()
        for y in (-150, 0, 150, 425, 700, 850):
            for deg in (-20, -10, 0, 10, 20):
                with self.subTest(y=y, deg=deg):
                    e, psi = lc.measure(self.render(y, math.radians(deg), cam), cam)
                    err = (e - y + la.LANE_W / 2) % la.LANE_W - la.LANE_W / 2
                    self.assertLess(abs(err), 30.0)
                    self.assertLess(abs(math.degrees(psi) - deg), 1.0)

    def test_empty_floor_gives_none(self):
        self.assertIsNone(lc.measure(np.full((720, 960, 3), 70, np.uint8)))


if __name__ == "__main__":
    unittest.main()
