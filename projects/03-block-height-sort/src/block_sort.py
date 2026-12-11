"""Measure nine taught pick cells and sort blocks into nine place cells.

BLOCK_MEASURE_ONLY=1 still moves the robot and probes blocks.
Placed blocks are recorded in experiments/block_state.json; src/block_reset.py
moves them back to the pick grid (shuffled by default).
BLOCK_ROBOT_SYSTEM only controls configuration-error handling; bringup chooses
whether the connected robot is real or virtual.
Height probing uses continuous BASE -Z force control, not positional Z steps.
"""
import os
import json
import math
import random
import time
import signal
import faulthandler

import rclpy
import DR_init
from rclpy.signals import SignalHandlerOptions

# ── 로봇 / 실행 모드 ─────────────────────────────────────────────
ROBOT_ID = "dsr01"            # ROS 네임스페이스 (bringup과 같아야 함)
ROBOT_MODEL = "m0609"         # 로봇 모델명
# 0: 실제 로봇 기준. TCP/Tool 설정 실패 시 즉시 중단
# 1: 가상 테스트용. TCP/Tool 설정 실패해도 경고만 하고 계속 진행
ROBOT_SYSTEM = int(os.environ.get("BLOCK_ROBOT_SYSTEM", "0"))
# BLOCK_MEASURE_ONLY=1 이면 9칸 높이 측정만 하고 블록은 옮기지 않음
MEASURE_ONLY = os.environ.get("BLOCK_MEASURE_ONLY", "0") == "1"
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

# ── 높이 (베이스 좌표계 Z, 단위 mm) ─────────────────────────────
SAFE_Z = 200.0         # 시작할 때 올라가는 안전 높이. 들고 이동하는 높이의 상한
TRANSFER_Z = 120.0     # 블록을 집고 옮길 때 칸 사이를 이동하는 높이 (최소값)
CARRY_CLEARANCE = 20.0 # 측정한 가장 높은 블록 윗면 + 이 여유가 TRANSFER_Z보다 높으면 자동으로 올려서 이동
SCAN_TRAVEL_Z = 110.0  # 높이 측정할 때 칸 사이를 이동하는 높이. 가장 높은 블록(접촉 Z 약 93)보다 약 17mm 위
SCAN_START_Z = 100.0   # 힘 제어 하강을 시작하는 높이 (여기까지는 위치 제어로 빠르게 내려감)
SCAN_MIN_Z = 45.0      # 힘 제어 하강 하한. 여기까지 접촉이 없으면 "블록 없음"으로 실패 처리

# ── 위치 제어 속도 (movel: vel = mm/s, acc = mm/s²) ──────────────
MOVE_VEL, MOVE_ACC = 150, 150  # 측정 단계의 칸 사이 이동 / 시작 시 SAFE_Z 상승 속도
PICK_ACC = 40                  # 측정 후 SCAN_TRAVEL_Z로 복귀할 때 가속도
# 옮기기: 빠른 구간 (TRANSFER_Z ↔ 바닥 + SLOW_ZONE, 칸 사이 이동, 들어 올리기)
TRANSFER_VEL, TRANSFER_ACC = 150, 300
# 옮기기: 느린 구간 (바닥 위 SLOW_ZONE mm 안에서만)
SLOW_ZONE = 10.0               # 집기·놓기 지점 위 이 거리(mm)만 느리게 내려감
PICK_VEL = 30                  # 느린 구간에서 집으러 내려가는 속도
PLACE_VEL = 30                 # 느린 구간에서 놓으러 내려가는 속도
SLOW_ACC = 100                 # 느린 구간 가속도
PICK_Z_OFFSET = 2.0            # 집을 때 티칭 높이보다 이만큼 덜 내려감 (mm). 바닥 충돌 방지
PLACE_Z_OFFSET = 5.0           # 놓을 때 티칭 높이보다 이만큼 덜 내려감 (mm). 바닥 충돌 방지
SCAN_VEL = 150.0               # SCAN_TRAVEL_Z → SCAN_START_Z 하강 속도 (v1: 80 → v2: 150)

# ── 힘 / 토크 판정 (단위 N, Nm. 툴 힘을 베이스 좌표계로 읽음) ──────
INIT_FORCE_CHECK = 5.0   # 측정 시작 전 X/Y/Z 힘이 이 값 이상이면 이미 뭔가 닿아 있다고 보고 실패
LATERAL_LIMIT = 5.0      # 하강 중 X 또는 Y 힘이 시작값 대비 이만큼 변하면 측면 충돌로 보고 중단
TOUCH_THRESHOLD = 2.5    # Z 힘이 시작값 대비 이만큼 변하면 블록 윗면 접촉으로 판단
FORCE_LIMIT = 20.0       # 어느 축이든 힘이 이 값 이상이면 과부하로 즉시 중단
TORQUE_LIMIT = 3.0       # 어느 축이든 토크가 이 값 이상이면 중단 (시작 전 검사에도 사용)

# ── 힘 제어 설정 ────────────────────────────────────────────────
# 순응 제어 강성 [X, Y, Z (N/m), Rx, Ry, Rz (Nm/rad)]. 작을수록 부드럽게 밀림
STIFFNESS = [3000, 3000, 3000, 200, 200, 200]
PROBE_FORCE = 15.0       # 하강할 때 -Z 방향으로 거는 목표 힘 (N). 이 힘으로 블록을 누르며 내려감
                         # 조건: 0 < TOUCH_THRESHOLD < PROBE_FORCE < FORCE_LIMIT
PROBE_TIMEOUT = 20.0     # 칸 하나의 힘 제어 하강 최대 시간 (s). 넘으면 실패
PROBE_INTERVAL = 0.02    # 하강 중 힘·위치를 확인하는 주기 (s) = 50 Hz

# ── 접촉 후 후퇴 ────────────────────────────────────────────────
BACKOFF_VEL = 20         # 접촉 후 위로 살짝 뗄 때 속도 (mm/s)
BACKOFF_ACC = 40         # 그때 가속도 (mm/s²)
SCAN_BACKOFF = 3.0       # 접촉 후 위로 뗄 거리 (mm)

# ── 그리퍼 / 기타 ───────────────────────────────────────────────
WAIT_GRIP = 0.5          # 그리퍼 열기·닫기 신호 후 기다리는 시간 (s)
N = 9                    # 블록 수 (3×3 격자)
# True: 티칭 자세의 기울기(약 3°)를 없애고 그리퍼를 수직(ry=180)으로 세움. 회전(yaw)은 티칭 그대로
# False(기본): 티칭 자세 그대로. 티칭은 블록을 쥔 상태에서 펜던트의 수평/수직 정렬 기능으로 했으므로
#   그 자세가 실제 그리퍼 끝 기준으로 맞음. 자세를 바꾸면 TCP를 중심으로 돌아 실제 그리퍼 끝 위치가 어긋남
#   (2026-12-11 True로 실행 시 첫 블록 놓기 하강 중 정지)
VERTICAL_TOOL = False
TCP_NAME = "GripperDA_v1"  # 펜던트에 등록된 TCP 이름 (그리퍼 끝 기준점)
TOOL_NAME = "Tool Weight"  # 펜던트에 등록된 툴 무게 설정 이름 (힘 측정 보정에 필요)


LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "experiments")


class RunLogger:
    """ROS logger that also appends every line to experiments/<timestamp>-run.log."""

    def __init__(self, ros_logger, suffix):
        self._ros = ros_logger
        name = f"{time.strftime('%Y-%m-%d-%H%M%S')}-{suffix}.log"
        self.path = os.path.normpath(os.path.join(LOG_DIR, name))
        try:
            os.makedirs(LOG_DIR, exist_ok=True)
            self._file = open(self.path, "a", encoding="utf-8")
        except OSError as exc:
            self._file = None
            ros_logger.warning(f"Log file disabled ({exc})")
        else:
            ros_logger.info(f"Logging to {self.path}")

    def _write(self, level, msg):
        if self._file:
            self._file.write(f"{time.strftime('%H:%M:%S')} [{level}] {msg}\n")
            self._file.flush()

    def info(self, msg):
        self._ros.info(msg)
        self._write("INFO", msg)

    def warning(self, msg):
        self._ros.warning(msg)
        self._write("WARN", msg)

    def error(self, msg):
        self._ros.error(msg)
        self._write("ERROR", msg)


# 블록 위치 기록: 정렬로 놓는 칸에 옮긴 블록 목록. block_reset.py가 이걸 보고 되돌림
STATE_PATH = os.path.normpath(os.path.join(LOG_DIR, "block_state.json"))


def load_state():
    try:
        with open(STATE_PATH, encoding="utf-8") as f:
            return json.load(f)
    except FileNotFoundError:
        return None


def save_state(state):
    # 중간에 멈춰도 파일이 깨지지 않도록 임시 파일에 쓴 뒤 교체
    tmp = STATE_PATH + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(state, f, indent=1)
    os.replace(tmp, STATE_PATH)


def main(args=None, mode="sort"):
    """mode="sort": 측정 후 정렬. mode="reset": 놓는 칸의 블록을 집는 칸으로 되돌림."""
    t_start = time.monotonic()
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("block_sort", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    suffix = "reset" if mode == "reset" else ("measure" if MEASURE_ONLY else "run")
    log = RunLogger(node.get_logger(), suffix)

    # Timing log: stage -> monotonic timestamp. Summary is printed at exit,
    # including on errors, so partial runs are also recorded.
    marks = {}
    measure_times, transfer_times = [], []

    def mark(stage):
        marks[stage] = time.monotonic()
        log.info(f"[TIME] {stage}: +{marks[stage] - t_start:.1f}s")

    def span(a, b):
        if a in marks and b in marks:
            return f"{marks[b] - marks[a]:.1f}s"
        return "-"

    def log_timing_summary(status):
        end = time.monotonic()
        lines = [
            f"[TIME] ===== Timing summary ({status}) =====",
            f"[TIME] Init (start -> ready):        {span('start', 'ready')}",
            f"[TIME] Measure (9 cells):            {span('measure_start', 'measure_done')}",
            f"[TIME] Transfer (pick & place):      {span('transfer_start', 'transfer_done')}",
            f"[TIME] Cycle (1st probe -> last place): {span('measure_start', 'transfer_done')}",
            f"[TIME] Total (start -> exit):        {end - t_start:.1f}s",
        ]
        if measure_times:
            lines.append("[TIME] Per-cell measure: "
                         + ", ".join(f"{t:.1f}" for t in measure_times)
                         + f" (avg {sum(measure_times) / len(measure_times):.1f}s)")
        if transfer_times:
            lines.append("[TIME] Per-block transfer: "
                         + ", ".join(f"{t:.1f}" for t in transfer_times)
                         + f" (avg {sum(transfer_times) / len(transfer_times):.1f}s)")
        for line in lines:
            log.info(line)

    # 멈춘 것처럼 보일 때: kill -USR1 <pid> 하면 현재 실행 위치(스택)가 로그 파일에 기록됨
    if log._file:
        faulthandler.register(signal.SIGUSR1, file=log._file, all_threads=True)
    marks["start"] = t_start
    log.info(f"[TIME] Start: {time.strftime('%Y-%m-%d %H:%M:%S')}")
    run_status = "aborted"

    log.info("[INIT] importing DSR_ROBOT2")
    try:
        from DSR_ROBOT2 import (
            set_singular_handling, set_velj, set_accj, set_velx, set_accx,
            set_tcp, set_tool, set_ref_coord, set_robot_mode,
            ROBOT_MODE_MANUAL, ROBOT_MODE_AUTONOMOUS,
            movel, wait, set_digital_output,
            get_current_posx, get_tool_force,
            task_compliance_ctrl, set_desired_force, release_compliance_ctrl, release_force,
            check_force_condition, check_position_condition,
            DR_AVOID, DR_BASE, DR_MV_MOD_REL, DR_FC_MOD_REL, DR_AXIS_Z, ON, OFF,
        )
        from DR_common2 import posx
    except ImportError as exc:
        log.error(f"Error importing DSR_ROBOT2: {exc}")
        node.destroy_node()
        rclpy.shutdown()
        raise

    def checked(fn, name):
        # label: 실패했을 때 어느 동작에서 멈췄는지 에러 메시지에 남기기 위한 이름
        def wrapper(*a, label=None, **kw):
            ret = fn(*a, **kw)
            if ret != 0:
                where = f" during '{label}'" if label else ""
                # 목표 Z만 남김. 실패 직후 로봇에 현재 위치를 물으면 응답 없이 멈출 수 있음
                # (2026-12-11 reset 중 get_current_posx에서 무한 대기)
                try:
                    z = f", target Z={a[0][2]:.1f}"
                except Exception:
                    z = ""
                raise RuntimeError(f"{name} failed{where} (ret={ret}{z}); check the pendant")
            return ret
        return wrapper

    movel = checked(movel, "movel")
    set_digital_output = checked(set_digital_output, "set_digital_output")
    force_active = False
    compliance_active = False

    def release_probe_force():
        nonlocal force_active
        if force_active:
            if release_force(time=0.0) != 0:
                raise RuntimeError("release_force failed; check pendant")
            force_active = False

    def release_probe_compliance():
        nonlocal compliance_active
        if compliance_active:
            if force_active:
                raise RuntimeError("Force release unconfirmed; retaining compliance, check pendant")
            if release_compliance_ctrl() != 0:
                raise RuntimeError("release_compliance_ctrl failed; check pendant")
            compliance_active = False

    # 티칭 좌표 posx(x, y, z, rx, ry, rz): 베이스 좌표계, 위치 mm / 자세 deg
    # p1~p4: 집는 격자의 네 꼭짓점, q1~q4: 놓는 격자의 네 꼭짓점
    # z는 그리퍼가 블록을 집는/놓는 높이. 측정 높이 = 접촉 Z - 이 z
    # 칸 번호 (make_grid): 1=p1, 3=p4, 7=p2, 9=p3 (1→2→3 은 p1→p4 방향)
    # 9칸 모두 꼭짓점 1(p1/q1)의 자세(rx, ry, rz)를 그대로 사용
    # (ry≈180이라 rx·rz 숫자는 달라 보여도 실제 그리퍼 방향 차이는 8개 꼭짓점 모두 1° 미만)
    p1 = posx(497.36, -146.95, 53.53, 134.13, 177.35, 134.86)
    p2 = posx(600.03, -146.72, 53.49, 134.50, 177.42, 135.06)
    p3 = posx(600.01, -42.64, 53.44, 139.60, 177.60, 140.15)
    p4 = posx(497.70, -42.02, 52.36, 149.97, 177.30, 150.68)
    q1 = posx(498.73, 4.93, 51.46, 159.99, 176.79, 160.57)
    q2 = posx(601.09, 5.08, 51.80, 159.81, 176.73, 160.13)
    q3 = posx(600.75, 106.86, 51.47, 160.11, 176.97, 160.32)
    q4 = posx(497.65, 107.49, 50.98, 165.69, 176.96, 165.53)

    # 그리퍼 제어: 디지털 출력 1번 ON = 닫기(잡기), 2번 ON = 열기
    def grasp():
        set_digital_output(2, OFF)
        set_digital_output(1, ON)
        wait(WAIT_GRIP)

    def release():
        set_digital_output(1, OFF)
        set_digital_output(2, ON)
        wait(WAIT_GRIP)

    def at_z(p, z):
        return posx(p[0], p[1], z, p[3], p[4], p[5])

    def make_grid(a, b, c, d):
        cells = []
        for r in range(3):
            for col in range(3):
                u, v = col / 2.0, r / 2.0
                xyz = [(1-u)*(1-v)*a[k] + (1-u)*v*b[k]
                       + u*v*c[k] + u*(1-v)*d[k] for k in range(3)]
                ry = 180.0 if VERTICAL_TOOL else a[4]
                cells.append(posx(*xyz, a[3], ry, a[5]))
        return cells

    def cur_posx():
        pos, _ = get_current_posx(ref=DR_BASE)
        if not isinstance(pos, (list, tuple)) or len(pos) != 6:
            raise RuntimeError("get_current_posx failed")
        if not all(math.isfinite(x) for x in pos):
            raise RuntimeError("Non-finite robot pose")
        return pos

    def read_force():
        force = get_tool_force(ref=DR_BASE)
        if not isinstance(force, (list, tuple)) or len(force) != 6:
            raise RuntimeError("get_tool_force failed")
        if not all(math.isfinite(x) for x in force):
            raise RuntimeError("Non-finite force feedback")
        return force

    def measure_height(p):
        nonlocal force_active, compliance_active
        # 측정 중에는 SAFE_Z 대신 SCAN_TRAVEL_Z로 칸 사이를 이동 (블록을 쥐고 있지 않으므로)
        app, start = at_z(p, SCAN_TRAVEL_Z), at_z(p, SCAN_START_Z)
        movel(app, vel=MOVE_VEL, acc=MOVE_ACC, ref=DR_BASE)
        if SCAN_START_Z < SCAN_TRAVEL_Z:
            movel(start, vel=SCAN_VEL, acc=MOVE_ACC, ref=DR_BASE)
        if set_ref_coord(DR_BASE) != 0:
            raise RuntimeError("set_ref_coord(DR_BASE) failed")
        detected = False
        measured_z = peak_force = contact_force = 0.0
        reason = "Probe not started"
        try:
            compliance_active = True
            if task_compliance_ctrl(stx=STIFFNESS, time=0.5) != 0:
                raise RuntimeError("task_compliance_ctrl failed")
            wait(0.5)
            f0 = read_force()
            if max(abs(x) for x in f0[:3]) >= INIT_FORCE_CHECK:
                reason = "Initial force error"
                return None
            if max(abs(x) for x in f0[3:6]) >= TORQUE_LIMIT:
                reason = "Initial torque error"
                return None

            force_active = True
            if set_desired_force(fd=[0, 0, -PROBE_FORCE, 0, 0, 0],
                                 dir=[0, 0, 1, 0, 0, 0],
                                 time=0.2, mod=DR_FC_MOD_REL) != 0:
                raise RuntimeError("set_desired_force failed; probing stopped")
            started = time.monotonic()
            reason = "Probe timeout"
            while time.monotonic() - started < PROBE_TIMEOUT:
                # No movel here: the controller generates continuous BASE -Z motion.
                f, current = read_force(), cur_posx()
                fx, fy, fz = abs(f[0]), abs(f[1]), abs(f[2])
                peak_force = max(peak_force, fx, fy, fz)
                if max(fx, fy, fz) >= FORCE_LIMIT:
                    reason = "Force limit exceeded"
                    break
                if max(abs(x) for x in f[3:6]) >= TORQUE_LIMIT:
                    reason = "Torque limit exceeded"
                    break
                if abs(f[0] - f0[0]) >= LATERAL_LIMIT:
                    reason = "X collision"
                    break
                if abs(f[1] - f0[1]) >= LATERAL_LIMIT:
                    reason = "Y collision"
                    break
                if current[2] <= SCAN_MIN_Z or check_position_condition(
                        DR_AXIS_Z, max=SCAN_MIN_Z, ref=DR_BASE) == 0:
                    reason = "Minimum Z reached"
                    break
                # The installed ROS wrapper returns 0 when a condition is met.
                contact = check_force_condition(
                    DR_AXIS_Z, min=TOUCH_THRESHOLD, ref=DR_BASE) == 0
                if contact and abs(f[2] - f0[2]) >= TOUCH_THRESHOLD:
                    measured_z = current[2]
                    contact_force = abs(f[2] - f0[2])
                    detected, reason = True, "Contact detected"
                    break
                time.sleep(PROBE_INTERVAL)
        finally:
            try:
                # Disable force before sending any positional retreat. On errors,
                # release controls without commanding automatic retreat motion.
                release_probe_force()
                if detected:
                    movel(posx(0, 0, SCAN_BACKOFF, 0, 0, 0), vel=BACKOFF_VEL,
                          acc=BACKOFF_ACC, ref=DR_BASE, mod=DR_MV_MOD_REL)
            finally:
                release_probe_compliance()
                log.info(f"Result: {reason} | peak F: {peak_force:.2f} | "
                         f"contact dF: {contact_force:.2f} | contact Z: {measured_z:.2f}")
        if not detected:
            return None
        movel(app, vel=MOVE_VEL, acc=PICK_ACC, ref=DR_BASE)
        # 블록 높이 (mm) = 접촉 순간 TCP Z - 티칭한 집기 높이 Z
        return measured_z - p[2]

    def sort_blocks(heights):
        order = list(range(N))
        for a in range(N - 1):
            for b in range(N - 1 - a):
                if heights[order[b]] > heights[order[b + 1]]:
                    order[b], order[b + 1] = order[b + 1], order[b]
        return order

    def pick_and_place(pick, place, carry_z):
        # 그리퍼는 이미 열려 있음 (옮기기 시작 전 한 번, 이후에는 직전 놓기에서 열림)
        pick_grip_z = pick[2] + PICK_Z_OFFSET     # 바닥에서 PICK_Z_OFFSET(mm) 위에서 집기
        place_drop_z = place[2] + PLACE_Z_OFFSET  # 바닥에서 PLACE_Z_OFFSET(mm) 위에서 놓기
        pick_up, place_up = at_z(pick, carry_z), at_z(place, carry_z)
        fast = dict(vel=TRANSFER_VEL, acc=TRANSFER_ACC, ref=DR_BASE)
        # 집기: 이동 높이에서 칸 위로 → 바닥 + SLOW_ZONE까지 빠르게 → 마지막 SLOW_ZONE만 느리게
        movel(pick_up, label="move to pick", **fast)
        movel(at_z(pick, pick_grip_z + SLOW_ZONE), label="pick fast down", **fast)
        movel(at_z(pick, pick_grip_z), vel=PICK_VEL, acc=SLOW_ACC, ref=DR_BASE,
              label="pick slow down")
        grasp()
        movel(pick_up, label="lift block", **fast)
        # 놓기: 같은 방식으로 빠르게 → 마지막 SLOW_ZONE만 느리게
        movel(place_up, label="carry to place", **fast)
        movel(at_z(place, place_drop_z + SLOW_ZONE), label="place fast down", **fast)
        movel(at_z(place, place_drop_z), vel=PLACE_VEL, acc=SLOW_ACC, ref=DR_BASE,
              label="place slow down")
        release()
        movel(place_up, label="lift after release", **fast)

    def safe_release():
        release_probe_force()
        release_probe_compliance()

    def initialize_singularity_handling():
        # This is the first ROS service request. Wait on the actual client
        # before sending it, rather than losing the request during discovery.
        from dsr_msgs2.srv import SetSingularityHandling
        client = node.create_client(
            SetSingularityHandling,
            f"/{ROBOT_ID}/dsr_controller2/motion/set_singularity_handling",
        )
        try:
            if not client.wait_for_service(timeout_sec=10.0):
                raise RuntimeError("Robot service unavailable; check bringup and ROS discovery")
            request = SetSingularityHandling.Request()
            request.mode = DR_AVOID
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            if not future.done():
                future.cancel()
                raise RuntimeError("Singularity configuration response timed out")
            response = future.result()
            if response is None or not response.success:
                raise RuntimeError("Singularity configuration failed")
        finally:
            node.destroy_client(client)

    initialized = False
    try:
        log.info("[INIT] set_singularity_handling")
        initialize_singularity_handling()
        initialized = True
        log.info("[INIT] set_velj/accj/velx/accx")
        # 전역 기본 속도. 이 코드의 movel은 모두 vel/acc를 직접 넘기므로 실제로는 거의 안 쓰임
        set_velj(60.0)               # 관절 속도 (deg/s)
        set_accj(100.0)              # 관절 가속도 (deg/s²)
        set_velx(250.0, 80.625)      # 작업공간 속도: 직선 mm/s, 회전 deg/s
        set_accx(1000.0, 322.5)      # 작업공간 가속도: 직선 mm/s², 회전 deg/s²

        log.info("[INIT] set_robot_mode(MANUAL)")
        ret_m1 = set_robot_mode(ROBOT_MODE_MANUAL)
        if ret_m1 != 0:
            raise RuntimeError(f"Cannot enter MANUAL mode (ret={ret_m1})")
        try:
            log.info("[INIT] set_tcp / set_tool")
            ret_tcp = set_tcp(TCP_NAME)
            ret_tool = set_tool(TOOL_NAME)
        finally:
            log.info("[INIT] set_robot_mode(AUTONOMOUS)")
            ret_m2 = set_robot_mode(ROBOT_MODE_AUTONOMOUS)
        log.info(f"MANUAL={ret_m1}, TCP '{TCP_NAME}'={ret_tcp}, "
                 f"Tool '{TOOL_NAME}'={ret_tool}, AUTONOMOUS={ret_m2}")
        if ret_m2 != 0:
            raise RuntimeError("Cannot enter AUTONOMOUS mode")
        if ret_tcp != 0 or ret_tool != 0:
            if ROBOT_SYSTEM == 0:
                raise RuntimeError("TCP/Tool configuration failed; no motion commanded")
            log.warning("TCP/Tool configuration failed; virtual-test flag permits continuation")

        if set_ref_coord(DR_BASE) != 0:
            raise RuntimeError("set_ref_coord(DR_BASE) failed")
        pick_cells = make_grid(p1, p2, p3, p4)
        place_cells = make_grid(q1, q2, q3, q4)
        if not SAFE_Z >= SCAN_TRAVEL_Z >= SCAN_START_Z > SCAN_MIN_Z:
            raise RuntimeError("Invalid Z configuration")
        if not 0 < TOUCH_THRESHOLD < PROBE_FORCE < FORCE_LIMIT:
            raise RuntimeError("Invalid probe force configuration")
        for i in range(N):
            if SAFE_Z <= pick_cells[i][2] or SAFE_Z <= place_cells[i][2]:
                raise RuntimeError(f"Cell {i+1} is above SAFE_Z")

        def compute_carry_z(max_height):
            # 들고 이동하는 높이: 가장 높은 블록 윗면 + CARRY_CLEARANCE 와 TRANSFER_Z 중 높은 쪽
            highest_top = max(c[2] for c in pick_cells + place_cells) + max_height
            carry_z = max(TRANSFER_Z, highest_top + CARRY_CLEARANCE)
            if carry_z > SAFE_Z:
                raise RuntimeError(f"Blocks too tall: carry height {carry_z:.1f} > SAFE_Z")
            lowest_slow = max(max(c[2] for c in pick_cells + place_cells) + PICK_Z_OFFSET,
                              max(c[2] for c in pick_cells + place_cells) + PLACE_Z_OFFSET) + SLOW_ZONE
            if lowest_slow >= carry_z:
                raise RuntimeError("Invalid transfer configuration: SLOW_ZONE reaches carry height")
            log.info(f"Carry height: {carry_z:.1f} (highest block top {highest_top:.1f})")
            return carry_z

        state = load_state()
        if mode == "sort" and not MEASURE_ONLY and state and state.get("placed"):
            cells = [e["place"] + 1 for e in state["placed"]]
            raise RuntimeError(
                f"Place cells {cells} may still hold blocks ({STATE_PATH}). "
                f"Run src/block_reset.py, or if you cleared them by hand: rm {STATE_PATH}")

        log.info("[INIT] read pose / lift to SAFE_Z")
        current = cur_posx()
        if current[2] < SAFE_Z:
            movel(at_z(current, SAFE_Z), vel=MOVE_VEL, acc=MOVE_ACC, ref=DR_BASE)
        grasp()
        mark("ready")

        if mode == "reset":
            if not state or not state.get("placed"):
                log.info(f"Nothing to reset ({STATE_PATH} lists no placed blocks)")
                run_status = "nothing to reset"
                return
            placed = list(state["placed"])
            # 비어 있는 집는 칸 = 정렬 때 블록을 꺼낸 칸들
            free = sorted(e["from"] for e in placed)
            if os.environ.get("BLOCK_RESET_SHUFFLE", "1") == "1":
                seed = int(os.environ.get("BLOCK_RESET_SEED", time.time_ns() % 1_000_000))
                targets = free[:]
                random.Random(seed).shuffle(targets)
                log.info(f"Reset mode: shuffle (seed={seed}; BLOCK_RESET_SEED={seed} repeats it)")
            else:
                targets = [e["from"] for e in placed]
                log.info("Reset mode: restore original cells")
            carry_z = compute_carry_z(max(state["heights"]))
            mark("transfer_start")
            release()  # 첫 블록을 집기 전에 그리퍼를 한 번만 엶
            for k, (e, t) in enumerate(zip(placed, targets)):
                log.info(f"Return place cell {e['place']+1} "
                         f"(h={e['height']:.1f}) to pick cell {t+1}")
                t_move = time.monotonic()
                pick_and_place(place_cells[e["place"]], pick_cells[t], carry_z)
                state["placed"].remove(e)
                save_state(state)
                transfer_times.append(time.monotonic() - t_move)
                log.info(f"Block {k+1}/{len(placed)} returned ({transfer_times[-1]:.1f}s)")
            mark("transfer_done")
            run_status = "reset complete"
            log.info("Reset Complete")
            return

        heights = [0.0] * N
        mark("measure_start")
        for i in range(N):
            t_cell = time.monotonic()
            h = measure_height(pick_cells[i])
            if h is None:
                raise RuntimeError(f"Measurement failed at cell {i+1}")
            heights[i] = h
            measure_times.append(time.monotonic() - t_cell)
            log.info(f"Cell {i+1} height: {h:.2f} ({measure_times[-1]:.1f}s)")
        mark("measure_done")

        order = sort_blocks(heights)
        log.info("Height: " + str([round(h, 2) for h in heights]))
        log.info("Order: " + str([o+1 for o in order]))
        if MEASURE_ONLY:
            log.info("BLOCK_MEASURE_ONLY=1: finished without transferring blocks")
            run_status = "measure-only"
            return
        carry_z = compute_carry_z(max(heights))
        state = {"heights": [round(h, 2) for h in heights], "placed": []}
        save_state(state)
        mark("transfer_start")
        release()  # 첫 블록을 집기 전에 그리퍼를 한 번만 엶 (측정 중에는 닫혀 있음)
        for j in range(N):
            log.info(f"Move cell {order[j]+1} to {j+1}")
            t_move = time.monotonic()
            pick_and_place(pick_cells[order[j]], place_cells[j], carry_z)
            state["placed"].append({"place": j, "from": order[j],
                                     "height": round(heights[order[j]], 2)})
            save_state(state)
            transfer_times.append(time.monotonic() - t_move)
            log.info(f"Block {j+1}/{N} placed ({transfer_times[-1]:.1f}s)")
        mark("transfer_done")
        run_status = "complete"
        log.info("Sorting Complete")
    except KeyboardInterrupt:
        run_status = "stopped by user"
        log.info("Program Stopped")
        if initialized:
            safe_release()
    except Exception as exc:
        run_status = f"error: {exc}"
        log.error(f"Robot Error: {exc}")
        if initialized:
            safe_release()
        raise
    finally:
        log_timing_summary(run_status)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
