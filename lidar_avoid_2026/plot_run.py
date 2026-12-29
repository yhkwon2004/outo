"""합성 주행 한 번을 위에서 본 그림(SVG)으로 그린다.  python3 plot_run.py > run.svg"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lidar_avoid as la  # noqa: E402
import simulate as sim  # noqa: E402

W, H, X0, K = 1100, 330, -1400.0, 1100 / 20400.0          # 화면 폭 · 높이, 왼쪽 끝 [mm], px/mm
BG, INK, SUB, BLUE, ORANGE = "#0b0f16", "#e8edf4", "#9aa7b8", "#7cc4ff", "#ffb35c"


def main(x2=7000.0, x3=14000.0, seed=0):
    cfg, r = la.Config(), sim.run(x2, x3, seed)
    y0 = 212.0

    def px(x, y):
        return f"{(x - X0) * K:.1f},{y0 - y * K:.1f}"

    def poly(P, style):
        return f'<polygon points="{" ".join(px(*p) for p in P)}" {style}/>'

    def label(x, y, s, color=INK, size=15, anchor="middle"):
        a, b = px(x, y).split(",")
        return (f'<text x="{a}" y="{b}" fill="{color}" font-size="{size}" '
                f'text-anchor="{anchor}">{s}</text>')

    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" '
           'font-family="Pretendard Variable, Pretendard, sans-serif" role="img">',
           '<title>라이다 장애물 회피 합성 주행 — 위에서 본 2차선 도로</title>',
           f'<rect width="{W}" height="{H}" fill="{BG}"/>']
    half = la.LANE_W / 2
    for y, dash in ((-half, ""), (half, ' stroke-dasharray="14 10"'), (3 * half, "")):
        (a, b), (c, d) = px(X0, y).split(","), px(X0 + W / K, y).split(",")
        out.append(f'<line x1="{a}" y1="{b}" x2="{c}" y2="{d}" stroke="{SUB}" stroke-width="1.6"{dash}/>')
    cars = [(sim.X1, la.INNER), (x2, la.HOME), (x3, la.INNER)]
    polys = [sim.rect(x, la.Y_LANE[k], 0.0, cfg.car_l, cfg.car_w) for x, k in cars]
    for i, (p, (x, k)) in enumerate(zip(polys, cars), 1):
        out.append(poly(p, f'fill="#3a4454" stroke="{SUB}"'))
        out.append(label(x, la.Y_LANE[k] - 90, f"장애물 {i}", INK, 12))
    tr = r["trace"]
    runs, cur = [], [tr[0]]
    for a, b in zip(tr, tr[1:]):
        if a[6] != b[6]:
            runs.append(cur)
            cur = [a]
        cur.append(b)
    for seg in runs + [cur]:
        color = ORANGE if seg[-1][6] == la.INNER else BLUE
        out.append(f'<polyline points="{" ".join(px(t[1], t[2]) for t in seg)}" fill="none" '
                   f'stroke="{color}" stroke-width="3"/>')
    t1, t2 = (e[0] for e in r["events"])
    for t in (t1, t2):
        k = int(round(t / sim.DT))
        x, y, th = tr[k - 1][1:4]
        off = cfg.car_l / 2 - cfg.rear
        out.append(poly(sim.rect(x + off * math.cos(th), y + off * math.sin(th), th, cfg.car_l, cfg.car_w),
                        f'fill="none" stroke="{INK}" stroke-width="2"'))
    k = int(round(t1 / sim.DT))
    x, y, th = tr[k - 1][1:4]
    segs = np.concatenate([sim.edges(p) for p in polys])
    scan = sim.fake_scan((x, y, th), segs, np.random.default_rng(1), cfg, ghost=0)
    xy = la.scan_to_xy(scan, cfg)
    P = la.to_lane(xy, y + cfg.lidar_x * math.sin(th), th) + (x + cfg.lidar_x * math.cos(th), 0)
    for q in P:
        a, b = px(*q).split(",")
        out.append(f'<circle cx="{a}" cy="{b}" r="2.6" fill="#7ee0a8"/>')
    ahead = tr[k - 1][7]
    out += [label(x + 300, -950, f"앞 {ahead / 1000:.1f} m에서 막힘 확인", INK),
            label(x + 300, -1330, "1차선으로 옮김", ORANGE),
            label(tr[int(round(t2 / sim.DT)) - 1][1] + 300, 1950, "지나온 뒤 2차선으로", BLUE),
            label(X0 + 200, 3 * half + 170, "1차선", SUB, 14, "start"),
            label(X0 + 200, -half - 350, "2차선 (출발)", SUB, 14, "start"),
            f'<text x="16" y="30" fill="{INK}" font-size="17" font-weight="600">'
            f'합성 시뮬레이션 — 장애물과 가장 가까울 때 {min(r["gaps"]):.0f} mm</text>',
            f'<text x="16" y="{H - 14}" fill="{SUB}" font-size="14">초록 점: 1차선으로 옮기기로 한 자리에서 본 '
            '합성 라이다 점 · 흰 상자: 차선을 바꾸기로 한 두 순간의 차 · 배치와 차체 치수는 예시 값</text>', '</svg>']
    print("\n".join(out))


if __name__ == "__main__":
    main()
