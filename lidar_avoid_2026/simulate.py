"""합성 시뮬레이션 — 장애물 차량 3대, 추첨 9가지 배치를 lidar_avoid.py로 지난다.

    python3 simulate.py

규정집 ver4.1의 배치를 따라 첫째는 1차선에 고정하고, 둘째(2차선) · 셋째(1차선)는
후보 위치 3곳씩 9가지로 둔다. 후보 위치의 거리는 예시 값이고, 코스는 직선으로 폈다.
스캔은 사각형 장애물과 벽에 빔을 쏘아 만든 합성 값이며 실제 센서 기록이 아니다.
차(plant)는 판단 코드가 믿는 값과 속도 · 핸들 속도 · 직진 위치가 다르게 둘 수 있다.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lidar_avoid as la  # noqa: E402

DT = 0.1                                  # 라이다 10 Hz로 가정
X0, X1 = -900.0, 1200.0                               # 첫 장애물 가운데 (1차선, 고정)
X2S = (6000.0, 7000.0, 8000.0)            # 둘째 — 2차선
X3S = (13000.0, 14000.0, 15000.0)         # 셋째 — 1차선
X_END = 18000.0                           # 회피 구간 끝


def rect(cx, cy, th, length, width):
    c, s = math.cos(th), math.sin(th)
    loc = [(length / 2, width / 2), (length / 2, -width / 2),
           (-length / 2, -width / 2), (-length / 2, width / 2)]
    return np.array([(cx + a * c - b * s, cy + a * s + b * c) for a, b in loc])


def edges(poly):
    return np.stack([poly, np.roll(poly, -1, axis=0)], axis=1)


def raycast(origin, phi, segs):
    """방향 phi [rad]로 쏜 빔마다 처음 닿는 거리 (안 닿으면 ∞)."""
    d = np.column_stack([np.cos(phi), np.sin(phi)])
    p, e = segs[:, 0] - origin, segs[:, 1] - segs[:, 0]
    den = d[:, None, 0] * e[None, :, 1] - d[:, None, 1] * e[None, :, 0]
    with np.errstate(divide="ignore", invalid="ignore"):
        r = (p[None, :, 0] * e[None, :, 1] - p[None, :, 1] * e[None, :, 0]) / den
        u = (p[None, :, 0] * d[:, None, 1] - p[None, :, 1] * d[:, None, 0]) / den
    hit = (np.abs(den) > 1e-9) & (r > 0) & (u >= 0) & (u <= 1)
    return np.where(hit, r, np.inf).min(axis=1)


def fake_scan(pose, segs, rng, cfg, noise=10.0, drop=0.03, ghost=1):
    """libLIDAR.scanning()과 같은 모양의 [각도°, 거리 mm] — 합성."""
    x, y, th = pose
    o = np.array([x + cfg.lidar_x * math.cos(th), y + cfg.lidar_x * math.sin(th)])
    deg = np.arange(0.0, 360.0, 1.0) + rng.uniform(0, 1)
    d = raycast(o, th - np.radians(deg - la.FRONT_DEG), segs)
    d = d + rng.normal(0, noise, d.shape)
    body = (deg < la.BLIND_DEG) | (deg > 360 - la.BLIND_DEG)
    d[body] = 160.0                                      # 차체에 맞고 돌아온 점
    d[rng.integers(0, len(d), ghost)] = rng.uniform(300, 5000, ghost)    # 유령 점
    keep = np.isfinite(d) & (rng.random(len(d)) > drop)
    return np.column_stack([deg[keep] % 360.0, d[keep]])


def fake_lane(pose, rng, p_miss=0.15):
    """lane_camera.measure()처럼 차선 하나 폭 안의 (e, psi) — 가끔 놓친다. 합성."""
    if rng.random() < p_miss:
        return None
    e = pose[1] + rng.normal(0, 20.0)
    return ((e + la.LANE_W / 2) % la.LANE_W - la.LANE_W / 2,
            pose[2] + rng.normal(0, math.radians(1.0)))


def gap(A, B):
    """볼록 다각형 사이 거리 (겹치면 0)."""
    for Q in (A, B):
        e = np.roll(Q, -1, axis=0) - Q
        n = np.column_stack([-e[:, 1], e[:, 0]])
        a, b = A @ n.T, B @ n.T
        if np.any((a.max(0) < b.min(0)) | (b.max(0) < a.min(0))):
            break
    else:
        return 0.0
    best = math.inf
    for P, S in ((A, edges(B)), (B, edges(A))):
        ab = S[:, 1] - S[:, 0]
        u = ((P[:, None] - S[:, 0]) * ab).sum(-1) / (ab * ab).sum(-1)
        foot = S[:, 0] + np.clip(u, 0, 1)[..., None] * ab
        best = min(best, float(np.hypot(*(P[:, None] - foot).transpose(2, 0, 1)).min()))
    return best


def run(x2=X2S[1], x3=X3S[1], seed=0, k_speed=1.0, k_rate=1.0, trim=0.0,
        lost=0.02, t_max=90.0, avoider=None, cars=None, feedback=True, shift=0.0):
    """한 번 달린 기록. k_speed · k_rate · trim: 실제 차와 설정 값의 차이,
    feedback: 아두이노가 가변저항 값을 돌려주는지, shift: 장애물이 중앙선 쪽으로 치우친 거리."""
    cfg = la.Config()
    av = avoider or la.LidarAvoider(cfg)
    rng = np.random.default_rng(seed)
    if cars is None:
        cars = [(X1, la.INNER), (x2, la.HOME), (x3, la.INNER)]
    polys = [rect(x, la.Y_LANE[k] + (shift if k == la.HOME else -shift), 0.0,
                  cfg.car_l, cfg.car_w) for x, k in cars]
    walls = [rect(8000.0, 4200.0, 0.0, 40000.0, 100.0),
             rect(8000.0, -2600.0, 0.0, 40000.0, 100.0)]
    segs = np.concatenate([edges(p) for p in polys + walls])
    pose, pot, v = (X0, 0.0, 0.0), la.POT_OFFSET[la.STRAIGHT], 0.0
    gaps, edge, trace, events = [math.inf] * len(polys), math.inf, [], []
    lane, stops = la.HOME, 0
    for k in range(int(t_max / DT)):
        scan = None if rng.random() < lost else fake_scan(pose, segs, rng, cfg)
        seen = round(pot) if feedback else None          # 아두이노가 돌려준 값
        cmd = av.step(scan, fake_lane(pose, rng), DT, seen)
        if cmd.lane != lane:
            events.append((k * DT, pose[0], cmd.lane))
            lane = cmd.lane
        stops += (v > 0.0 and not cmd.go)                # 달리다 멈춘 주기
        target = la.POT_OFFSET[la.LETTERS.index(cmd.letter)]
        step = cfg.pot_rate * k_rate * DT
        pot += max(-step, min(step, target - pot))
        v += ((cfg.speed * k_speed if cmd.go else 0.0) - v) * 0.35
        x, y, th = pose
        ds, cur = v * DT, math.tan(la.steer_angle(pot + trim, cfg)) / cfg.wheelbase
        mid = th + ds * cur / 2
        pose = (x + ds * math.cos(mid), y + ds * math.sin(mid), th + ds * cur)
        off = cfg.car_l / 2 - cfg.rear
        body = rect(pose[0] + off * math.cos(pose[2]), pose[1] + off * math.sin(pose[2]),
                    pose[2], cfg.car_l, cfg.car_w)
        gaps = [min(g, gap(body, p)) for g, p in zip(gaps, polys)]
        edge = min(edge, body[:, 1].min() + la.LANE_W / 2,
                   la.Y_LANE[1] + la.LANE_W / 2 - body[:, 1].max())
        trace.append((k * DT, *pose, cmd.letter, cmd.go, cmd.lane, cmd.ahead))
        if pose[0] > X_END:
            break
    return dict(gaps=gaps, edge=edge, trace=trace, events=events, stops=stops,
                done=pose[0] > X_END, lane=lane, y=pose[1], t=len(trace) * DT)


def main():
    print("=== avoid ===")
    print("합성 시뮬레이션 · 장애물 3대 · 예시 배치 9가지")
    print("둘째[mm] 셋째[mm] 변경  장애물과 최소 간격[mm]  바깥선[mm]")
    worst, hits = math.inf, 0
    for x2 in X2S:
        for x3 in X3S:
            r = run(x2, x3)
            g = " ".join(f"{v:4.0f}" for v in r["gaps"])
            worst = min(worst, *r["gaps"])
            hits += min(r["gaps"]) <= 0.0
            print(f"{x2:7.0f}  {x3:7.0f}  {len(r['events'])}번   {g}"
                  f"          {r['edge']:4.0f}")
    print(f"가장 좁은 간격 {worst:.0f} mm · 충돌 {hits}번")


if __name__ == "__main__":
    main()
