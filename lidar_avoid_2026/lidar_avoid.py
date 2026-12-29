"""라이다 장애물 회피 — 판단과 조향 (2026.12 추가, NumPy만 사용).

2024년 대회 코드(WKU_ik/WKU_ik/mission)는 앞쪽 초음파 센서 두 개로 장애물을 보고,
정해진 시간만큼 핸들을 꺾어 옆 차선으로 옮겼다. 이 파일은 같은 차량 · 같은 시리얼
문자를 쓰되, 장애물을 2D 라이다로 보고 거리를 재면서 옮기고 돌아온다. 대회 때 달린
코드가 아니며, 합성 스캔으로만 시험했다(실제 차량에서는 아직 돌려 보지 않음).

한 주기(라이다 한 바퀴)마다
  1. 차선 추정   카메라가 잰 (횡오차, 방향)에 속도 · 조향으로 셈한 이동을 더해 이어 간다
  2. 장애물 지도  스캔을 차선 좌표로 옮기고, 차체에 가려진 뒤쪽은 지나온 점을 기억한다
                (다가오는 장애물이 줄어드는 거리로 실제 속도도 잰다)
  3. 차선 고르기  앞이 막히면 빈 차선으로, 지나온 뒤에는 출발 차선으로 (두 번 연속 확인)
  4. 조향 문자    고른 차선 중심으로 가는 조향각을 'a' ~ 'i' 아홉 칸 중 하나로 바꾼다

좌표: 라이다 각은 시계 방향 +, 차량 좌표는 앞 +x · 왼쪽 +y, 거리 mm, 각 rad.
차선 좌표 (X, Y): X는 라이다에서 도로 방향, Y는 2차선(바깥, 출발 차선) 중심에서 왼쪽.
"""
import math
from dataclasses import dataclass

import numpy as np

# ── 규정집 · 2024 원본에서 온 값 ───────────────────────────────────────────
LANE_W = 850.0        # 도로 폭 [mm] (규정집 ver4.1)
FRONT_DEG = 180.0     # 라이다 정면 각 — parking.py의 앞쪽 창이 180~220°, 오른쪽이 270°
BLIND_DEG = 50.0      # parking.py: "후방 각도 50미만, 310초과 불가" (차체에 가린 듯)
LETTERS = "abcdefghi"  # mission.py가 보내는 조향 문자, 왼쪽 → 오른쪽
STRAIGHT = 4          # 'e' — mission.py의 FORWARD
# 문자마다 가변저항이 머무는 값(가운데 middle 기준) — mission_stop_line222.ino의 check_direc
POT_OFFSET = np.array([17, 14, 10, 7, 4, 1, -3, -6, -11], float)

HOME, INNER = 0, 1            # 2차선(바깥, 출발) · 1차선(안쪽)
Y_LANE = (0.0, LANE_W)        # 차선 중심 [mm]


@dataclass(frozen=True)
class Config:
    """예시 값 — 실제 차량에서 재서 바꿔야 한다."""
    car_l: float = 1050.0      # 차체 길이 [mm]
    car_w: float = 580.0       # 차체 폭 [mm]
    wheelbase: float = 700.0   # 축간거리 [mm]
    rear: float = 200.0        # 뒷바퀴 축 → 차체 뒤 끝 [mm]
    lidar_x: float = 750.0     # 뒷바퀴 축 → 라이다 [mm]
    deg_per_count: float = 1.7  # 가변저항 한 칸에 앞바퀴가 도는 각 [°]
    pot_rate: float = 25.0     # 핸들 모터 속도 [칸/s]
    speed: float = 400.0       # 주행 속도의 처음 추정값 [mm/s]
    d_min: float = 150.0       # 이보다 가까운 점은 버림 [mm]
    d_max: float = 6000.0      # 이보다 먼 점은 버림 [mm]
    m_lat: float = 100.0       # 통로 반폭 = 차폭 / 2 + m_lat
    m_back: float = 200.0      # 차 뒤 끝보다 이만큼 더 지나야 '지나옴'
    m_side: float = 300.0      # 차 옆을 볼 때 차 앞 끝에서 더 보는 길이
    m_mid: float = 60.0        # 차 옆을 볼 때 중앙선을 넘어온 것까지 보는 폭
    m_gain: float = 800.0      # 옆 차선이 이만큼은 더 비어 있어야 옮긴다
    d_trig: float = 2600.0     # 앞 여유가 이보다 짧으면 옮긴다
    d_ret: float = 2800.0      # 2차선 여유가 이보다 길면 돌아온다 (> d_trig)
    d_stop: float = 450.0      # 지금 조향으로 이만큼 가는 길에 점이 있으면 멈춘다
    m_stop: float = 30.0       # 멈춤 검사에서 차폭에 더하는 여유 [mm]
    n_near: int = 3            # 한두 점의 잡음은 무시 — n번째로 가까운 점을 쓴다
    n_confirm: int = 2         # 같은 판단이 연속 이만큼 나와야 차선을 바꾼다
    n_scan: int = 40           # 점이 이보다 적은 스캔은 쓰지 않는다
    t_lost: float = 0.4        # 스캔을 이만큼 못 받으면 멈춘다 [s]
    t_blind: float = 1.5       # 카메라가 차선을 이만큼 못 보면 멈춘다 [s]
    k_e: float = 1.0 / 1100.0  # 횡오차 이득 [1/mm]
    k_h: float = 2.2           # 방향 이득 [1/s]
    psi_max: float = math.radians(24.0)   # 차선에 대해 가장 크게 트는 각
    a_cam: float = 0.4         # 카메라 측정을 반영하는 비율 (0 ~ 1)
    a_trim: float = 0.05       # 방향 차이를 조향 치우침으로 모으는 비율


@dataclass
class Command:
    letter: str      # 'a' ~ 'i' 조향 문자
    go: bool         # False면 멈춤
    lane: int        # 따라갈 차선 (0 = 2차선, 1 = 1차선)
    ahead: float     # 그 차선의 앞 여유 [mm]
    note: str = ""


# ── 1. 스캔 → 차량 좌표 ────────────────────────────────────────────────────
def scan_to_xy(scan, cfg=Config()):
    """libLIDAR.scanning()의 [각도°, 거리 mm] → 라이다 기준 (x 앞, y 왼쪽)."""
    a, d = np.asarray(scan, float).reshape(-1, 2).T
    a = a % 360.0
    ok = (d >= cfg.d_min) & (d <= cfg.d_max)
    ok &= (a >= BLIND_DEG) & (a <= 360.0 - BLIND_DEG)      # 차체에 가린 뒤쪽
    b = np.radians(a[ok] - FRONT_DEG)                      # 정면 0, 시계 방향 +
    return np.column_stack([d[ok] * np.cos(b), -d[ok] * np.sin(b)])


def to_lane(xy, y_lidar, psi):
    """라이다 좌표 → 차선 좌표. y_lidar: 라이다의 Y, psi: 차선에 대한 차의 방향."""
    c, s = math.cos(psi), math.sin(psi)
    return np.column_stack([xy[:, 0] * c - xy[:, 1] * s,
                            y_lidar + xy[:, 0] * s + xy[:, 1] * c])


# ── 2. 차선 추정 · 장애물 지도 ─────────────────────────────────────────────
class LaneTracker:
    """뒷바퀴 축의 횡위치 y · 방향 psi. 카메라가 차선을 놓쳐도 셈으로 이어 간다."""

    def __init__(self, cfg):
        self.cfg, self.y, self.psi, self.pot = cfg, 0.0, 0.0, POT_OFFSET[STRAIGHT]
        self.v, self.trim = cfg.speed, 0.0     # 실제 속도 · 'e'에서도 남는 조향 치우침

    def predict(self, letter, moving, dt, pot=None):
        """조향과 속도로 한 주기 뒤를 셈한다. 도로 방향 이동 거리를 돌려준다.

        pot: 아두이노가 보낸 가변저항 값(middle 기준). 없으면 보낸 문자로 짐작한다.
        """
        c = self.cfg
        gap = POT_OFFSET[LETTERS.index(letter)] - self.pot
        self.pot += max(-c.pot_rate * dt, min(c.pot_rate * dt, gap))
        if pot is not None:
            self.pot = pot
        ds = self.v * dt if moving else 0.0
        delta = steer_angle(self.pot, c) + self.trim
        mid = self.psi + ds * math.tan(delta) / (2 * c.wheelbase)
        self.y += ds * math.sin(mid)
        self.psi += 2 * (mid - self.psi)
        return ds * math.cos(mid)

    def correct(self, e, psi):
        """카메라 측정: 지금 보이는 차선 중심에서 왼쪽으로 e [mm], 방향 psi [rad].

        카메라는 몇 차선인지 모르므로, 셈한 위치에 가까운 쪽 차선으로 본다.
        셈한 값과 너무 다르면 쓰지 않고 False를 돌려준다.
        """
        y = min((c + e for c in Y_LANE), key=lambda v: abs(v - self.y))
        if abs(y - self.y) >= LANE_W / 2 or abs(psi - self.psi) >= math.radians(25):
            return False
        self.y += self.cfg.a_cam * (y - self.y)
        self.trim += self.cfg.a_trim * (psi - self.psi)
        self.trim = max(-0.08, min(0.08, self.trim))
        self.psi += self.cfg.a_cam * (psi - self.psi)
        return True


class SpeedGauge:
    """앞쪽 장애물까지의 거리가 줄어드는 빠르기로 차의 실제 속도를 잰다.

    바퀴 회전 센서가 없어 속도는 짐작 값에서 시작한다. 짐작이 틀리면 차선을 옮기는 동안
    셈한 위치가 어긋나므로, 멈춰 있는 장애물에 다가갈 때 라이다로 바로잡는다.
    """
    SPAN, X_NEAR = 0.8, 800.0          # 재는 시간 [s], 이보다 가까우면 쓰지 않음 [mm]

    def __init__(self):
        self.track = {HOME: [], INNER: []}

    def update(self, P, v, t, cfg):
        for lane, tr in self.track.items():
            if tr and t - tr[-1][0] < 0.02:      # 거의 동시에 온 스캔
                continue
            x = clearance(P, lane, self.X_NEAR, cfg)
            if tr and not 0.3 < (tr[-1][1] - x) / (v * (t - tr[-1][0])) < 2.0:
                tr.clear()                       # 다른 물체로 바뀜 · 안 보임
            if math.isfinite(x):
                tr.append((t, x))
            if len(tr) > 2 and t - tr[0][0] >= self.SPAN:
                seen = (tr[0][1] - x) / (t - tr.pop(0)[0])
                v += 0.15 * (seen - v)
        return max(0.5 * cfg.speed, min(1.6 * cfg.speed, v))

    def reset(self):
        for tr in self.track.values():
            tr.clear()


class ObstacleMap:
    """차선 좌표의 장애물 점. 보이는 곳은 새 스캔으로 바꾸고, 가린 뒤쪽만 기억한다."""

    def __init__(self):
        self.P = np.empty((0, 2))

    def move(self, ds):
        self.P = self.P - (ds, 0.0)

    def update(self, P_new, y_lidar, psi):
        rel = self.P - (0.0, y_lidar)
        deg = np.degrees(np.arctan2(rel[:, 1], rel[:, 0]) - psi)
        off = np.abs((deg + 180.0) % 360.0 - 180.0)        # 정면에서 벗어난 각
        hidden = (off > 180.0 - BLIND_DEG) & (self.P[:, 0] > -2500.0)
        self.P = np.vstack([P_new, self.P[hidden]])


# ── 3. 차선 고르기 ─────────────────────────────────────────────────────────
def clearance(P, lane, x_lo, cfg):
    """차선 통로 안에서 x_lo보다 앞에 있는 장애물까지의 거리 (없으면 ∞)."""
    half = cfg.car_w / 2 + cfg.m_lat
    x = P[(np.abs(P[:, 1] - Y_LANE[lane]) <= half) & (P[:, 0] > x_lo), 0]
    if len(x) < cfg.n_near:
        return math.inf
    return float(np.partition(x, cfg.n_near - 1)[cfg.n_near - 1])


def beside(P, lane, cfg):
    """차 옆(뒤 끝 ~ 코앞)의 그 차선 쪽에 무엇이 있는가. 중앙선 쪽으로 치우친 것도 잡는다."""
    lo = -(cfg.lidar_x + cfg.rear + cfg.m_back)
    hi = cfg.car_l - cfg.rear - cfg.lidar_x + cfg.m_side
    y = (P[:, 1] - LANE_W / 2) * (1 if lane == INNER else -1)     # 중앙선에서 그 차선 쪽으로
    near = (P[:, 0] > lo) & (P[:, 0] < hi) & (y > -cfg.m_mid) & (y < LANE_W)
    return near.sum() >= cfg.n_near


def choose_lane(P, cur, cfg):
    """옆에 무엇이 있으면 그대로 → 지나왔으면 2차선으로 → 앞이 막혔으면 빈 차선으로."""
    back = -(cfg.lidar_x + cfg.rear + cfg.m_back)     # 차 뒤 끝 너머
    other = INNER if cur == HOME else HOME
    if beside(P, other, cfg):
        return cur
    if cur != HOME and clearance(P, HOME, back, cfg) >= cfg.d_ret:
        return HOME
    ahead = clearance(P, cur, 0.0, cfg)
    if ahead >= cfg.d_trig:
        return cur
    return other if clearance(P, other, back, cfg) > ahead + cfg.m_gain else cur


# ── 4. 조향 ────────────────────────────────────────────────────────────────
def steer_angle(pot, cfg):
    """가변저항 값(middle 기준) → 앞바퀴 각 [rad], 왼쪽 +. 'e'가 직진."""
    return math.radians((pot - POT_OFFSET[STRAIGHT]) * cfg.deg_per_count)


def steer_letter(e, psi, v, cfg, trim=0.0):
    """횡오차 e(왼쪽 +) · 방향 psi → 가장 가까운 조향 문자."""
    want = -max(-cfg.psi_max, min(cfg.psi_max, math.atan(cfg.k_e * e)))
    delta = math.atan(-cfg.wheelbase * cfg.k_h * (psi - want) / v)
    angles = [steer_angle(p, cfg) + trim for p in POT_OFFSET]
    return LETTERS[int(np.argmin([abs(a - delta) for a in angles]))]


def path_blocked(P, tracker, delta, cfg):
    """지금 조향각으로 d_stop만큼 가는 동안 차체가 덮는 곳에 점이 n_near개 이상인가."""
    x, y, th = 0.0, tracker.y, tracker.psi              # 뒷바퀴 축, X는 상대값
    Q = P + (cfg.lidar_x * math.cos(th), 0.0)           # 라이다 기준 → 뒷바퀴 축 기준
    half, front = cfg.car_w / 2 + cfg.m_stop, cfg.car_l - cfg.rear
    ds = 50.0
    for _ in range(int(cfg.d_stop / ds)):
        th += ds * math.tan(delta) / cfg.wheelbase
        x, y = x + ds * math.cos(th), y + ds * math.sin(th)
        dx, dy = Q[:, 0] - x, Q[:, 1] - y
        fx = dx * math.cos(th) + dy * math.sin(th)
        fy = -dx * math.sin(th) + dy * math.cos(th)
        hit = (fx > -cfg.rear) & (fx < front) & (np.abs(fy) < half)      # 차체 전체
        if hit.sum() >= cfg.n_near:
            return True
    return False


# ── 한 주기 ────────────────────────────────────────────────────────────────
class LidarAvoider:
    """step()을 라이다 한 바퀴마다 부른다. 돌려준 letter · go를 아두이노로 보낸다."""

    def __init__(self, cfg=Config()):
        self.cfg, self.track, self.map = cfg, LaneTracker(cfg), ObstacleMap()
        self.gauge, self.t, self.t_move = SpeedGauge(), 0.0, 0.0
        self.lane, self.want, self.count, self.lost = HOME, HOME, 0, 0.0
        self.blind = math.inf                    # 차선을 한 번 본 뒤에야 움직인다
        self.last = Command(LETTERS[STRAIGHT], False, HOME, math.inf, "준비")

    def step(self, scan, lane_meas, dt, pot=None):
        """scan: [각도, 거리] 배열 또는 None, lane_meas: (e, psi) 또는 None,
        pot: 아두이노가 보낸 핸들 가변저항 값(middle 기준) 또는 None."""
        c, t = self.cfg, self.track
        self.t += dt
        self.t_move = self.t_move + dt if self.last.go else 0.0
        self.map.move(t.predict(self.last.letter, self.last.go, dt, pot))
        seen = lane_meas is not None and t.correct(*lane_meas)
        self.blind = 0.0 if seen else self.blind + dt
        y_lidar = t.y + c.lidar_x * math.sin(t.psi)
        if scan is not None and len(scan) >= c.n_scan:
            self.lost = 0.0
            self.map.update(to_lane(scan_to_xy(scan, c), y_lidar, t.psi),
                            y_lidar, t.psi)
            if self.t_move > 1.0:                # 속도가 붙은 뒤에만 잰다
                t.v = self.gauge.update(self.map.P, t.v, self.t, c)
            else:
                self.gauge.reset()
            self._decide()
        else:
            self.lost += dt
        P, note = self.map.P, ""
        letter = steer_letter(t.y - Y_LANE[self.lane], t.psi, t.v, c, t.trim)
        go = True
        if self.lost >= c.t_lost:
            go, note = False, "라이다 끊김"
        elif self.blind >= c.t_blind:
            go, note = False, "차선 안 보임"
        elif path_blocked(P, t, steer_angle(t.pot, c) + t.trim, c):
            go, note = False, "앞이 가까움"
        self.last = Command(letter, go, self.lane,
                            clearance(P, self.lane, 0.0, c), note)
        return self.last

    def _decide(self):
        """같은 판단이 n_confirm번 이어질 때만 차선을 바꾼다."""
        pick = choose_lane(self.map.P, self.lane, self.cfg)
        self.count = self.count + 1 if pick == self.want else 1
        self.want = pick
        if pick != self.lane and self.count >= self.cfg.n_confirm:
            self.lane = pick
