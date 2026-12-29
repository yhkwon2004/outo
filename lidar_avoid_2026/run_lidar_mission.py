"""실제 차량용 실행 파일 — 카메라 · 라이다를 읽어 회피하고 아두이노로 문자를 보낸다.

    python run_lidar_mission.py --lidar COM5 --camera 1 --dry-run      # 판단만 화면에
    python run_lidar_mission.py --lidar COM5 --arduino COM6 --camera 1 # 바로 출발한다

아두이노에는 lidar_drive/lidar_drive.ino를 올린다. 라이다 · 시리얼은 2024년 대회 폴더의
Function_Library.py(성균관대학교 자동화연구실 교육용 라이브러리)를 그대로 불러 쓴다.
끝내기: 영상 창에서 q 또는 Ctrl+C. 어떻게 끝나든 정지 문자('1')를 보낸다.

실제 차량에서는 아직 돌려 보지 않았다. --dry-run으로 판단을 먼저 보고, 아두이노를 이어
처음 돌릴 때는 바퀴를 띄운 채 조향 방향과 정지를 확인할 것.
신호등 · 정지선 · 주차는 다루지 않는다(2024년 코드 참고).
"""
import argparse
import contextlib
import math
import os
import queue
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
MISSION_2024 = os.path.join(HERE, "..", "WKU_ik", "WKU_ik", "mission")


class Quit(Exception):
    """영상 창에서 q를 눌렀다."""


def steady(start, reset, error, tries=5):
    """스캔을 읽다 error가 나면 라이다를 되돌리고 다시 읽는다. 연속 tries번 실패하면 그만둔다."""
    fails = 0
    while True:
        try:
            for scan in start():
                fails = 0
                yield scan
            return
        except error:
            fails += 1
            if fails >= tries:
                raise
            reset()


def live(scans, wait=0.2):
    """라이다를 따로 읽어 가장 새 스캔만 넘긴다. wait초 동안 오지 않으면 None을 넘긴다.

    라이다가 조용히 끊기면 읽는 쪽이 끝없이 기다리므로, 판단하는 쪽까지 멈추지 않게 나눈다.
    """
    box, quit_ = queue.Queue(maxsize=1), threading.Event()

    def put(item):
        while True:
            try:
                return box.put_nowait(item)
            except queue.Full:
                with contextlib.suppress(queue.Empty):
                    box.get_nowait()                 # 밀린 스캔은 버린다

    def pump():
        end = None
        try:
            for scan in scans:
                if quit_.is_set():
                    return
                put(("scan", scan))
        except Exception as err:                     # 포트가 빠짐 등
            end = err
        put(("end", end))

    reader = threading.Thread(target=pump, daemon=True)
    reader.start()
    try:
        while True:
            try:
                kind, item = box.get(timeout=wait)
            except queue.Empty:
                kind, item = "scan", None
            if kind == "end":
                if item is not None:
                    raise item
                return
            yield item
    finally:
        quit_.set()
        reader.join(1.0)


def read_pot(comm, buf):
    """아두이노가 보낸 'P4' 줄 중 마지막 값 (없으면 None). buf: 덜 온 줄을 모으는 bytearray."""
    if comm is None:
        return None
    buf += comm.read(comm.in_waiting)
    *lines, rest = bytes(buf).split(b"\n")
    buf[:] = rest
    for line in reversed(lines):
        try:
            if line.startswith(b"P"):
                return float(line[1:])
        except ValueError:
            pass
    return None


def drive(scans, frames, comm, measure, avoider, clock=time.perf_counter, out=print):
    """라이다 한 바퀴(또는 끊김을 알리는 None)마다 판단하고 문자를 보낸다.

    조향 문자 · 차선 · 멈춤이 바뀔 때마다 한 줄 적고, 끝나면 정지 문자를 보낸다."""
    send = (lambda s: comm.write(s.encode())) if comm is not None else (lambda s: None)
    buf, before, last = bytearray(), clock(), None
    try:
        send("j2")                                   # 첫 판단의 'k'가 갈 때까지 멈춰 둔다
        for scan in scans:
            frame = frames()                         # 못 읽으면 None
            seen = None if frame is None else measure(frame)
            now = clock()
            cmd = avoider.step(scan, seen, min(now - before, 0.3), read_pot(comm, buf))
            before = now
            send(cmd.letter + ("k" if cmd.go else "j"))
            if (cmd.lane, cmd.letter, cmd.go) != last:
                ahead = "비어 있음" if math.isinf(cmd.ahead) else f"{cmd.ahead:.0f} mm"
                out(f"{2 - cmd.lane}차선 · 앞 {ahead} · {cmd.letter} {cmd.note}")
                last = (cmd.lane, cmd.letter, cmd.go)
    except Quit:
        pass
    finally:
        send("1")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--lidar", required=True, help="라이다 포트 (예: COM5)")
    ap.add_argument("--arduino", help="아두이노 포트 (예: COM6)")
    ap.add_argument("--camera", type=int, default=1, help="차선 카메라 번호")
    ap.add_argument("--dry-run", action="store_true", help="아두이노 없이 판단만")
    a = ap.parse_args()
    if not a.dry_run and not a.arduino:
        ap.error("--arduino 포트를 적거나 --dry-run을 쓰세요")

    sys.path[:0] = [HERE, MISSION_2024]
    import cv2
    import Function_Library as fl
    import lane_camera
    import lidar_avoid
    from rplidar import RPLidarException

    cap = cv2.VideoCapture(a.camera)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)              # 밀린 영상 대신 방금 영상
    comm = None if a.dry_run else fl.libARDUINO().init(a.arduino, 9600)
    lidar = fl.libLIDAR(a.lidar)

    def frames():
        ok, img = cap.read()
        if ok:
            cv2.imshow("lane", img)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            raise Quit
        return img if ok else None

    def show(line):
        print(time.strftime("%H:%M:%S"), line)

    try:
        lidar.init()
        lidar.setRPM(600)                            # 이름과 달리 모터 세기(PWM) 값이다
        with contextlib.closing(live(steady(lidar.scanning, lidar.lidar.stop,
                                            RPLidarException))) as scans:
            drive(scans, frames, comm, lane_camera.measure,
                  lidar_avoid.LidarAvoider(), out=show)
    except KeyboardInterrupt:
        print("정지")
    finally:
        lidar.stop()
        cap.release()
        cv2.destroyAllWindows()
        if comm is not None:
            comm.close()


if __name__ == "__main__":
    main()
