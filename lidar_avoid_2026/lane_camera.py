"""카메라 한 장 → 차선에 대한 차의 횡오차 · 방향 (2026.12 추가, OpenCV 필요).

2024년 mission_stop_line.py는 차선 두 개를 찾아 곧바로 조향 문자를 골랐다. 라이다 회피는 '차선에서
얼마나 벗어났는가'를 거리로 알아야 해서, 같은 방식(Canny → Hough 직선)으로 찾은 선을
카메라 높이 · 숙인 각으로 바닥에 내려 거리와 방향을 계산한다. 바닥은 평평하다고 본다.
"""
import math
from dataclasses import dataclass

import cv2
import numpy as np

LANE_W = 850.0                 # 도로 폭 [mm] (규정집 ver4.1)


@dataclass(frozen=True)
class Camera:
    """예시 값 — 실제 카메라에서 재서 바꿔야 한다. 영상은 480 × 360으로 줄여 쓴다."""
    f: float = 480.0           # 초점 거리 [px]
    pitch: float = math.radians(15.0)   # 아래로 숙인 각
    height: float = 650.0      # 카메라 높이 [mm]
    x: float = 600.0           # 뒷바퀴 축 → 카메라 [mm]


SIZE, TOP = (480, 360), 190    # 처리 크기, 관심 영역 위 끝 (mission.py의 ROI와 같은 높이)


def find_lines(frame):
    """관심 영역의 차선 후보 직선 → (아래 끝에서의 x, 위 끝에서의 x, 길이) 목록."""
    img = cv2.resize(frame, SIZE, interpolation=cv2.INTER_AREA)
    gray = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (7, 7), 0)
    edge = cv2.Canny(gray, 60, 180)
    edge[:TOP] = 0
    seg = cv2.HoughLinesP(edge, 1, np.pi / 180, 25, minLineLength=30, maxLineGap=20)
    out, bottom = [], SIZE[1] - 1
    for x1, y1, x2, y2 in np.reshape(seg if seg is not None else [], (-1, 4)).astype(float):
        if abs(y2 - y1) < 0.35 * abs(x2 - x1) or abs(y2 - y1) < 15:
            continue                                   # 가로선(정지선 등)은 버린다
        k = (x2 - x1) / (y2 - y1)
        out.append((x1 + k * (bottom - y1), x1 + k * (TOP - y1), math.hypot(x2 - x1, y2 - y1)))
    return out


def merge(lines, tol=45.0):
    """아래 끝 x가 가까운 직선을 묶어 길이로 가중 평균한다 → (N, 2)."""
    groups = []
    for ln in sorted(lines):
        if groups and ln[0] - groups[-1][-1][0] < tol:
            groups[-1].append(ln)
        else:
            groups.append([ln])
    return [np.average([g[:2] for g in grp], axis=0, weights=[g[2] for g in grp])
            for grp in groups if sum(g[2] for g in grp) > 60.0]


def ground(u, v, cam):
    """영상의 점 (px) → 바닥의 점: 뒷바퀴 축에서 앞으로 X, 왼쪽으로 Y [mm]."""
    a, b = (u - SIZE[0] / 2) / cam.f, (v - SIZE[1] / 2) / cam.f
    c, s = math.cos(cam.pitch), math.sin(cam.pitch)
    t = cam.height / (b * c + s)                       # 카메라 높이만큼 내려가는 배율
    return cam.x + (c - b * s) * t, -a * t


def line_pose(line, cam):
    """차선 하나 → (차선까지 왼쪽으로 떨어진 거리 [mm], 차선에 대한 차의 방향 [rad])."""
    x1, y1 = ground(line[0], SIZE[1] - 1, cam)
    x2, y2 = ground(line[1], TOP, cam)
    psi = -math.atan2(y2 - y1, x2 - x1)
    return y1 * math.cos(psi) + x1 * math.sin(psi), psi


def measure(frame, cam=Camera()):
    """영상 → 지금 달리는 차선 중심에 대한 (e [mm], psi [rad]). 왼쪽 +, 못 찾으면 None.

    도로에 그린 선은 모두 850 mm 간격이라, 하나만 보여도 차선 중심까지의 거리를 안다.
    여러 개가 보이면 방향이 서로 맞는 것만 평균한다.
    """
    found = [line_pose(ln, cam) for ln in merge(find_lines(frame))]
    found = [(d, p) for d, p in found if abs(p) < math.radians(35) and abs(d) < 1.5 * LANE_W]
    if not found:
        return None
    psi = float(np.median([p for _, p in found]))
    same = [(d, p) for d, p in found if abs(p - psi) < math.radians(4)]
    if not same:
        return None
    psi = float(np.mean([p for _, p in same]))
    first = LANE_W / 2 - min(same, key=lambda q: abs(q[0]))[0]     # 가장 가까운 선 기준
    e = np.mean([first + (LANE_W / 2 - d - first + LANE_W / 2) % LANE_W - LANE_W / 2
                 for d, _ in same])
    return float((e + LANE_W / 2) % LANE_W - LANE_W / 2), psi
