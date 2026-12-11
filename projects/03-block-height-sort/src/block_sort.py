"""Measure nine taught pick cells and sort blocks into nine place cells.

BLOCK_MEASURE_ONLY=1 still moves the robot and probes blocks.
BLOCK_ROBOT_SYSTEM only controls configuration-error handling; bringup chooses
whether the connected robot is real or virtual.
Height probing uses continuous BASE -Z force control, not positional Z steps.
"""
import os
import math
import time

import rclpy
import DR_init
from rclpy.signals import SignalHandlerOptions

ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
ROBOT_SYSTEM = int(os.environ.get("BLOCK_ROBOT_SYSTEM", "0"))
MEASURE_ONLY = os.environ.get("BLOCK_MEASURE_ONLY", "0") == "1"
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

SAFE_Z = 200.0
SCAN_START_Z = 100.0
SCAN_MIN_Z = 45.0
MOVE_VEL, MOVE_ACC = 150, 150
PICK_VEL, PICK_ACC = 30, 40
PLACE_VEL = 30
SCAN_VEL = 150.0
INIT_FORCE_CHECK = 5.0
LATERAL_LIMIT = 5.0
TOUCH_THRESHOLD = 2.5
FORCE_LIMIT = 15.0
TORQUE_LIMIT = 3.0
STIFFNESS = [3000, 3000, 3000, 200, 200, 200]
PROBE_FORCE = 8.0
PROBE_TIMEOUT = 20.0
PROBE_INTERVAL = 0.02
BACKOFF_VEL = 20
BACKOFF_ACC = 40
SCAN_BACKOFF = 3.0
WAIT_GRIP = 0.5
N = 9
TCP_NAME = "GripperDA_v1"
TOOL_NAME = "Tool Weight"


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("block_sort", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    log = node.get_logger()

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
        def wrapper(*a, **kw):
            ret = fn(*a, **kw)
            if ret != 0:
                raise RuntimeError(f"{name} failed (ret={ret}); check the pendant")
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

    # User-supplied teaching points; coordinates are in the base frame.
    p1 = posx(497.36, -146.95, 53.53, 134.13, 177.35, 134.86)
    p2 = posx(600.03, -146.72, 53.49, 134.50, 177.42, 135.06)
    p3 = posx(600.01, -42.64, 53.44, 139.60, 177.60, 140.15)
    p4 = posx(497.70, -42.02, 52.36, 149.97, 177.30, 150.68)
    q1 = posx(498.73, 4.93, 51.46, 159.99, 176.79, 160.57)
    q2 = posx(601.09, 5.08, 51.80, 159.81, 176.73, 160.13)
    q3 = posx(600.75, 106.86, 51.47, 160.11, 176.97, 160.32)
    q4 = posx(497.65, 107.49, 50.98, 165.69, 176.96, 165.53)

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
                cells.append(posx(*xyz, a[3], a[4], a[5]))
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
        app, start = at_z(p, SAFE_Z), at_z(p, SCAN_START_Z)
        movel(app, vel=MOVE_VEL, acc=MOVE_ACC, ref=DR_BASE)
        if SCAN_START_Z < SAFE_Z:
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
        return measured_z - p[2]

    def sort_blocks(heights):
        order = list(range(N))
        for a in range(N - 1):
            for b in range(N - 1 - a):
                if heights[order[b]] > heights[order[b + 1]]:
                    order[b], order[b + 1] = order[b + 1], order[b]
        return order

    def pick_and_place(pick, place):
        pick_app, place_app = at_z(pick, SAFE_Z), at_z(place, SAFE_Z)
        movel(pick_app, vel=MOVE_VEL, acc=MOVE_ACC, ref=DR_BASE)
        release()
        movel(pick, vel=PICK_VEL, acc=PICK_ACC, ref=DR_BASE)
        grasp()
        movel(pick_app, vel=PICK_VEL, acc=PICK_ACC, ref=DR_BASE)
        movel(place_app, vel=MOVE_VEL, acc=MOVE_ACC, ref=DR_BASE)
        movel(place, vel=PLACE_VEL, acc=PICK_ACC, ref=DR_BASE)
        release()
        movel(place_app, vel=MOVE_VEL, acc=PICK_ACC, ref=DR_BASE)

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
        initialize_singularity_handling()
        initialized = True
        set_velj(60.0)
        set_accj(100.0)
        set_velx(250.0, 80.625)
        set_accx(1000.0, 322.5)

        ret_m1 = set_robot_mode(ROBOT_MODE_MANUAL)
        if ret_m1 != 0:
            raise RuntimeError(f"Cannot enter MANUAL mode (ret={ret_m1})")
        try:
            ret_tcp = set_tcp(TCP_NAME)
            ret_tool = set_tool(TOOL_NAME)
        finally:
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
        if not SAFE_Z >= SCAN_START_Z > SCAN_MIN_Z:
            raise RuntimeError("Invalid Z configuration")
        if not 0 < TOUCH_THRESHOLD < PROBE_FORCE < FORCE_LIMIT:
            raise RuntimeError("Invalid probe force configuration")
        for i in range(N):
            if SAFE_Z <= pick_cells[i][2] or SAFE_Z <= place_cells[i][2]:
                raise RuntimeError(f"Cell {i+1} is above SAFE_Z")

        current = cur_posx()
        if current[2] < SAFE_Z:
            movel(at_z(current, SAFE_Z), vel=MOVE_VEL, acc=MOVE_ACC, ref=DR_BASE)
        grasp()
        heights = [0.0] * N
        for i in range(N):
            h = measure_height(pick_cells[i])
            if h is None:
                raise RuntimeError(f"Measurement failed at cell {i+1}")
            heights[i] = h
            log.info(f"Cell {i+1} height: {h:.2f}")

        order = sort_blocks(heights)
        log.info("Height: " + str([round(h, 2) for h in heights]))
        log.info("Order: " + str([o+1 for o in order]))
        if MEASURE_ONLY:
            log.info("BLOCK_MEASURE_ONLY=1: finished without transferring blocks")
            return
        for j in range(N):
            log.info(f"Move cell {order[j]+1} to {j+1}")
            pick_and_place(pick_cells[order[j]], place_cells[j])
        log.info("Sorting Complete")
    except KeyboardInterrupt:
        log.info("Program Stopped")
        if initialized:
            safe_release()
    except Exception as exc:
        log.error(f"Robot Error: {exc}")
        if initialized:
            safe_release()
        raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
