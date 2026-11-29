# ==============================================================================
# AUTOMATED UNIT TEST SUITE — FLL BIOGLOW™ SPIKE PRIME 3.6.1 MASTER BASE LIBRARY
# Verifies src/bioglow_base_library.py against docs/standards/spike-prime-3-6-1-coding-standard.md
#
# Run locally with Python 3:
#   python test_bioglow_base_lib.py
# ==============================================================================

import ast
import asyncio
import sys
import types


class MockClock:
    def __init__(self):
        self.now_ms = 0

    def advance(self, ms):
        self.now_ms += ms


class MockSpikePhysics:
    """
    Faithful SPIKE Prime 3.6.1 physics & firmware simulator:
      - Native motion_sensor.tilt_angles()[0] is CCW-positive decidegrees [-1799, +1800]
      - motor_pair.move() steering +100 = pivot right (CW), -100 = pivot left (CCW)
      - motor.run_for_degrees() simulates realistic firmware deceleration inside the
        final 25° (dropping below 35% of full speed!) before clamping cleanly at target
      - Tracks ownership handoff events between motor_pair and individual motor.run()
    """
    def __init__(self):
        self.clock = MockClock()
        self.wheel_circ_in = 6.89
        self.track_width_in = 4.50
        self.left_fwd = -1
        self.right_fwd = 1

        self.motors = {
            p: {
                "vel": 0.0,
                "pos": 0.0,
                "stop_mode": None,
                "jammed": False,
                "jam_at_pos": None,  # Optional position where arm jams mid-stroke
                "target_pos": None,  # Set by firmware run_for_degrees
                "target_stop": None,
            }
            for p in ("A", "B", "C", "D")
        }
        self.paired = {}
        self.ownership_log = []

        # True robot pose (native SPIKE yaw_ccw_deg: +CCW/Left, -CW/Right)
        self.x_in = 0.0
        self.yaw_ccw_deg = 0.0
        self.invert_gyro_sign_fault = False
        self.gyro_frozen = False
        self.gyro_reset_delay_ms = 25
        self._pending_yaw_reset_at = None
        self.gyro_stable = True
        self.yaw_face = None
        self.gyro_drift_dps = 0.0

        self.chassis_stalled = False
        self.wall_at_in = None
        self.wheel_stall_at_in = {"A": None, "C": None}
        self.jitter_queue_ms = []

        self.color_fn = None
        self.color_values = {"E": 50, "F": 50}
        self.color_queues = {"E": [], "F": []}
        self.distance_queues = {}

        self.matrix_history = []
        self.led_history = []
        self.beep_history = []
        self.buttons = {"LEFT": False, "RIGHT": False}
        self.button_script = []
        self.tick_count = 0
        self.max_drive_vel_seen = 0.0
        self.min_nonzero_drive_vel_seen = 9999.0

    def reset(self):
        self.__init__()

    def step_physics(self, dt_ms):
        extra = self.jitter_queue_ms.pop(0) if self.jitter_queue_ms else 0
        dt_ms = dt_ms + extra
        self.clock.advance(dt_ms)
        self.tick_count += 1
        dt_s = dt_ms / 1000.0

        for evt in list(self.button_script):
            if self.clock.now_ms >= evt[0]:
                self.buttons[evt[1]] = evt[2]
                self.button_script.remove(evt)

        if self._pending_yaw_reset_at is not None and self.clock.now_ms >= self._pending_yaw_reset_at:
            self.yaw_ccw_deg = 0.0
            self._pending_yaw_reset_at = None

        # Advance attachment motors B & D with realistic firmware decel ramp
        for p in ("B", "D"):
            m = self.motors[p]
            if m["jammed"] or m["vel"] == 0.0:
                continue
            if m["jam_at_pos"] is not None and abs(m["pos"]) >= m["jam_at_pos"]:
                continue

            eff_vel = m["vel"]
            if m["target_pos"] is not None:
                rem = m["target_pos"] - m["pos"]
                abs_rem = abs(rem)
                # Simulate firmware slowing below 35% speed over final 25°
                if abs_rem < 25.0:
                    scale = max(0.08, abs_rem / 25.0)
                    sign = 1.0 if eff_vel >= 0 else -1.0
                    eff_vel = sign * max(40.0, abs(eff_vel) * scale)

                step_deg = eff_vel * dt_s
                if (rem >= 0 and step_deg >= rem) or (rem <= 0 and step_deg <= rem):
                    m["pos"] = m["target_pos"]  # Exact firmware clamp: 0° overshoot
                    m["vel"] = 0.0
                    m["stop_mode"] = m["target_stop"]
                    m["target_pos"] = None
                    continue
                m["pos"] += step_deg
            else:
                m["pos"] += eff_vel * dt_s

        # Advance drive motors A & C
        ma = self.motors["A"]
        mc = self.motors["C"]
        for m in (ma, mc):
            av = abs(m["vel"])
            if av > 0:
                self.max_drive_vel_seen = max(self.max_drive_vel_seen, av)
                self.min_nonzero_drive_vel_seen = min(self.min_nonzero_drive_vel_seen, av)

        va_fwd = 0.0 if (ma["jammed"] or self.chassis_stalled) else ma["vel"] * self.left_fwd
        vc_fwd = 0.0 if (mc["jammed"] or self.chassis_stalled) else mc["vel"] * self.right_fwd

        if self.wheel_stall_at_in["A"] is not None:
            if (abs(ma["pos"]) / 360.0 * self.wheel_circ_in) >= self.wheel_stall_at_in["A"]:
                va_fwd = 0.0
        if self.wheel_stall_at_in["C"] is not None:
            if (abs(mc["pos"]) / 360.0 * self.wheel_circ_in) >= self.wheel_stall_at_in["C"]:
                vc_fwd = 0.0

        if self.wall_at_in is not None and self.x_in >= self.wall_at_in and (va_fwd + vc_fwd) > 0:
            va_fwd = 0.0
            vc_fwd = 0.0

        d_left_deg = va_fwd * dt_s
        d_right_deg = vc_fwd * dt_s
        ma["pos"] += d_left_deg * self.left_fwd
        mc["pos"] += d_right_deg * self.right_fwd

        d_left_in = (d_left_deg / 360.0) * self.wheel_circ_in
        d_right_in = (d_right_deg / 360.0) * self.wheel_circ_in
        d_center = (d_left_in + d_right_in) / 2.0
        # Differential drive: right faster than left -> turns CCW (+ native SPIKE yaw)
        d_theta_ccw_deg = ((d_right_in - d_left_in) / self.track_width_in) * (180.0 / 3.14159265)

        self.x_in += d_center
        if not self.gyro_frozen:
            raw_ccw = self.yaw_ccw_deg + d_theta_ccw_deg + (self.gyro_drift_dps * dt_s)
            self.yaw_ccw_deg = ((raw_ccw + 180.0) % 360.0) - 180.0

    def read_color(self, p):
        if self.color_queues[p]:
            return self.color_queues[p].pop(0)
        if self.color_fn is not None:
            return self.color_fn(p, self.x_in, -self.yaw_ccw_deg, self.tick_count)
        return self.color_values[p]


SIM = MockSpikePhysics()


def install_mocks():
    import time as real_time
    real_time.ticks_ms = lambda: SIM.clock.now_ms
    real_time.ticks_diff = lambda a, b: a - b

    hub = types.ModuleType("hub")
    port = types.SimpleNamespace(A="A", B="B", C="C", D="D", E="E", F="F")

    class MotionSensor:
        TOP = 0
        @staticmethod
        def set_yaw_face(face):
            SIM.yaw_face = face
        @staticmethod
        def stable():
            return SIM.gyro_stable
        @staticmethod
        def reset_yaw(angle=0):
            SIM._pending_yaw_reset_at = SIM.clock.now_ms + SIM.gyro_reset_delay_ms
        @staticmethod
        def tilt_angles():
            sign = -1.0 if SIM.invert_gyro_sign_fault else 1.0
            return (int(round(SIM.yaw_ccw_deg * 10 * sign)), 0, 0)

    class LightMatrix:
        IMAGE_YES = "IMAGE_YES"
        IMAGE_NO = "IMAGE_NO"
        @staticmethod
        def write(txt):
            SIM.matrix_history.append(("write", str(txt)))
        @staticmethod
        def show_image(img):
            SIM.matrix_history.append(("image", img))

    class Light:
        POWER = 0
        @staticmethod
        def color(led, col):
            SIM.led_history.append((led, col))

    class Button:
        LEFT = "LEFT"
        RIGHT = "RIGHT"
        @staticmethod
        def pressed(btn):
            return 1 if SIM.buttons[btn] else 0

    class Sound:
        @staticmethod
        async def beep(freq=440, dur=500, vol=100):
            SIM.beep_history.append((freq, dur))
            SIM.step_physics(min(dur, 20))

    hub.port = port
    hub.motion_sensor = MotionSensor
    hub.light_matrix = LightMatrix
    hub.light = Light
    hub.button = Button
    hub.sound = Sound

    col = types.ModuleType("color")
    col.BLACK, col.RED, col.GREEN, col.BLUE, col.YELLOW, col.WHITE = 0, 9, 6, 3, 7, 10

    cs = types.ModuleType("color_sensor")
    cs.reflection = lambda p: SIM.read_color(p)

    ds = types.ModuleType("distance_sensor")
    ds.distance = lambda p: SIM.distance_queues[p].pop(0) if SIM.distance_queues.get(p) else -1

    mot = types.ModuleType("motor")
    mot.COAST, mot.BRAKE, mot.HOLD = 0, 1, 2

    def m_run(p, vel):
        if p in ("A", "C"):
            SIM.ownership_log.append(("ind_run", p, vel))
        SIM.motors[p]["target_pos"] = None
        SIM.motors[p]["vel"] = float(vel)

    def m_run_for_degrees(p, degrees, velocity, *, stop=mot.BRAKE):
        m = SIM.motors[p]
        direction = 1 if degrees >= 0 else -1
        m["target_pos"] = m["pos"] + float(degrees)
        m["target_stop"] = stop
        m["vel"] = abs(float(velocity)) * direction
        return None

    def m_stop(p, stop=mot.BRAKE):
        if p in ("A", "C"):
            SIM.ownership_log.append(("ind_stop", p, stop))
        SIM.motors[p]["vel"] = 0.0
        SIM.motors[p]["target_pos"] = None
        SIM.motors[p]["stop_mode"] = stop

    def m_reset_rel(p, pos=0):
        SIM.motors[p]["pos"] = float(pos)

    def m_rel_pos(p):
        return int(round(SIM.motors[p]["pos"]))

    mot.run = m_run
    mot.run_for_degrees = m_run_for_degrees
    mot.stop = m_stop
    mot.reset_relative_position = m_reset_rel
    mot.relative_position = m_rel_pos

    mp = types.ModuleType("motor_pair")
    mp.PAIR_1 = 0

    def mp_pair(pair_id, lp, rp):
        SIM.paired[pair_id] = (lp, rp)

    def mp_move(pair_id, steering, velocity=360):
        lp, rp = SIM.paired[pair_id]
        SIM.ownership_log.append(("pair_move", steering, velocity))
        s = max(-100, min(100, steering))
        if s >= 0:
            l_scale, r_scale = 1.0, 1.0 - (s / 50.0)
        else:
            l_scale, r_scale = 1.0 + (s / 50.0), 1.0
        SIM.motors[lp]["vel"] = velocity * l_scale * SIM.left_fwd
        SIM.motors[rp]["vel"] = velocity * r_scale * SIM.right_fwd

    def mp_stop(pair_id, stop=mot.BRAKE):
        lp, rp = SIM.paired[pair_id]
        SIM.ownership_log.append(("pair_stop", stop))
        SIM.motors[lp]["vel"] = 0.0
        SIM.motors[rp]["vel"] = 0.0
        SIM.motors[lp]["stop_mode"] = stop
        SIM.motors[rp]["stop_mode"] = stop

    mp.pair = mp_pair
    mp.move = mp_move
    mp.stop = mp_stop

    rl = types.ModuleType("runloop")
    async def sleep_ms(ms):
        SIM.step_physics(ms)
        await asyncio.sleep(0)
    async def until(fn, timeout=0):
        t0 = SIM.clock.now_ms
        while not fn():
            SIM.step_physics(5)
            await asyncio.sleep(0)
            if timeout and (SIM.clock.now_ms - t0) >= timeout:
                return
    rl.sleep_ms = sleep_ms
    rl.until = until
    rl.run = lambda *coros: [c.close() for c in coros if hasattr(c, "close")]

    sys.modules["hub"] = hub
    sys.modules["color"] = col
    sys.modules["color_sensor"] = cs
    sys.modules["distance_sensor"] = ds
    sys.modules["motor"] = mot
    sys.modules["motor_pair"] = mp
    sys.modules["runloop"] = rl


import os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
install_mocks()
import bioglow_base_library as lib
import motor, motor_pair


async def run_all_tests():
    results = []

    def check(tid, name, cond, detail=""):
        status = "PASS" if cond else "FAIL"
        results.append((status, tid, name, detail))
        print(f"[{status}] {tid}: {name}" + (f" — {detail}" if detail else ""))

    def prep():
        SIM.reset()
        motor_pair.pair(motor_pair.PAIR_1, lib.LEFT_MOTOR, lib.RIGHT_MOTOR)
        lib.MAT_OFFSET_DEG = 0.0
        lib.CAL["left"] = dict(lib.DEFAULT_LEFT_CAL)
        lib.CAL["right"] = dict(lib.DEFAULT_RIGHT_CAL)
        lib.CAL["calibrated"] = False
        lib.DOCK_MAP.clear()
        lib.DOCK_MAP.update({"farm": "M15", "city": "M14", "mine": "M13"})

    def diag_mat(p, x, yaw_cw, tick):
        if 1.0 <= x < 2.0:
            return 90
        if 2.0 <= x < 3.0:
            return 10
        return 45

    # --------------------------------------------------------------------------
    # T01: Untethered AST, Per-Sensor Defaults, Retuned Kd, No Sweep / Redundant Helpers
    # --------------------------------------------------------------------------
    with open(os.path.join(os.path.dirname(lib.__file__), "bioglow_base_library.py")) as f:
        src = f.read()
    tree = ast.parse(src)
    mods = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for a in node.names:
                mods.add(a.name.split(".")[0])
        elif isinstance(node, ast.ImportFrom) and node.module:
            mods.add(node.module.split(".")[0])

    req_consts = (
        "WHEEL_CIRCUMFERENCE_IN", "TRACK_WIDTH_IN", "MAT_OFFSET_DEG",
        "HORIZ_LINE_NORTH_DEG", "HORIZ_LINE_SOUTH_DEG",
        "TOP_LEFT_DIAG_HEADING_DEG", "TOP_RIGHT_DIAG_HEADING_DEG",
        "BOTTOM_DIAG_LINE_HEADING_DEG",
        "SPRINT_SPEED", "GENTLE_SPEED", "MIN_DRIVE_SPEED", "BREAKAWAY_DRIVE_SPEED",
        "SQUARE_SPEED", "FINE_SQUARE_SPEED", "MAX_TURN_SPEED", "MIN_TURN_SPEED",
        "DRIVE_KP", "DRIVE_KD", "TURN_KP", "TURN_KD",
        "DEFAULT_LEFT_WHITE", "DEFAULT_LEFT_BLACK", "DEFAULT_RIGHT_WHITE", "DEFAULT_RIGHT_BLACK",
    )
    all_consts = all(hasattr(lib, c) for c in req_consts)
    clean_removals = (
        (not hasattr(lib, "run_0_calibrate_sweep"))
        and (not hasattr(lib, "apply_heading_offset"))
        and ("heading_offset" not in lib.RUN_STATE)
    )
    kd_ok = (0.001 <= lib.DRIVE_KD <= 0.005) and (0.020 <= lib.TURN_KD <= 0.040)
    check("T01", "AST untethered, constants, retuned Kd, sweep & redundant offset removed",
          ("app" not in mods) and all_consts and clean_removals and kd_ok and lib.SPRINT_SPEED <= 650,
          f"DRIVE_KD={lib.DRIVE_KD}, TURN_KD={lib.TURN_KD}, clean_removals={clean_removals}")

    # --------------------------------------------------------------------------
    # T02: CW-Positive Sign Convention & Shortest-Path ±180° Wrap
    # --------------------------------------------------------------------------
    prep()
    await lib.init_run("T02_CW")
    ok_r = await lib.turn_to(90.0)
    yaw_r, raw_ccw_r = lib.get_yaw(), SIM.yaw_ccw_deg
    ok_l = await lib.turn_to(-90.0)
    yaw_l, raw_ccw_l = lib.get_yaw(), SIM.yaw_ccw_deg
    SIM.yaw_ccw_deg = -170.0  # +170° CW
    ok_wrap = await lib.turn_to(-170.0)
    wrap_err = abs(lib.angle_error(-170.0, lib.get_yaw()))
    check("T02", "CW-positive turns (+90=Right, -90=Left) & ±180° shortest path",
          ok_r and ok_l and ok_wrap and abs(yaw_r - 90.0) <= 1.0 and raw_ccw_r < -88.0
          and abs(yaw_l - (-90.0)) <= 1.0 and raw_ccw_l > 88.0 and wrap_err <= 1.0,
          f"+90->yaw={yaw_r:.1f}, -90->yaw={yaw_l:.1f}, wrap_err={wrap_err:.2f}")

    # --------------------------------------------------------------------------
    # T03: Mandatory CW Sign Bench Check (Pass & Inverted-Sign Fault Detection)
    # --------------------------------------------------------------------------
    prep()
    ok_bench = await lib.bench_check_cw_sign()
    prep()
    SIM.invert_gyro_sign_fault = True
    bad_bench = await lib.bench_check_cw_sign()
    check("T03", "bench_check_cw_sign passes normal wiring & flags inverted sign",
          ok_bench and (not bad_bench) and ("SIGN_INV" in lib.RUN_STATE["fails"]),
          f"normal={ok_bench}, inverted={bad_bench}")

    # --------------------------------------------------------------------------
    # T04: Unified yaw_origin_deg + MAT_OFFSET_DEG Sign & Self-Clearing line_square
    # --------------------------------------------------------------------------
    prep()
    lib.MAT_OFFSET_DEG = 2.5  # Robot starts skewed +2.5° CW of true mat North
    h0 = await lib.init_run("T04_UNIFIED_OFFSET", start_heading=0.0)
    origin_after_init = lib.RUN_STATE["yaw_origin_deg"]
    # Turning to true East (90.0°) from +2.5° skew requires only +87.5° CW rotation!
    await lib.turn_to(90.0)
    raw_rot_before = lib.raw_cw_yaw()
    yaw_before = lib.get_yaw()
    # Now square on horizontal North line -> overwrites yaw_origin_deg to 0.0!
    SIM.x_in = 0.0
    SIM.color_fn = diag_mat
    await lib.line_square(max_inches=6.0, reset_gyro=True, line_heading_deg=lib.HORIZ_LINE_NORTH_DEG)
    origin_after_sq = lib.RUN_STATE["yaw_origin_deg"]
    await lib.turn_to(90.0)
    raw_rot_after = lib.raw_cw_yaw()
    check("T04", "Unified yaw_origin_deg applies MAT_OFFSET (+2.5°->87.5° turn) & clears on line_square",
          h0 == 0.0 and abs(origin_after_init - 2.5) < 0.01 and abs(raw_rot_before - 87.5) <= 1.2
          and abs(yaw_before - 90.0) <= 1.2 and origin_after_sq == 0.0 and abs(raw_rot_after - 90.0) <= 1.2,
          f"rot_before={raw_rot_before:.1f}°, origin_sq={origin_after_sq:.1f}°, rot_after={raw_rot_after:.1f}°")

    # --------------------------------------------------------------------------
    # T05: Bottom-Center Diagonal Global Heading Origin (60° -> Turn to 0° North)
    # --------------------------------------------------------------------------
    prep()
    lib.MAT_OFFSET_DEG = 2.0
    await lib.init_run("T05_DIAG")
    SIM.color_fn = diag_mat
    ok_sq = await lib.line_square(
        max_inches=6.0, two_pass=True, reset_gyro=True,
        line_heading_deg=lib.BOTTOM_DIAG_LINE_HEADING_DEG
    )
    yaw_diag = lib.get_yaw()
    ok_n = await lib.turn_to(0.0)
    yaw_n = lib.get_yaw()
    check("T05", "Diagonal line_square sets yaw_origin=60° & turn_to(0°) faces true North",
          ok_sq and abs(yaw_diag - 60.0) < 0.5 and ok_n and abs(yaw_n) <= 1.0
          and lib.RUN_STATE["fail_count"] == 0,
          f"diag={yaw_diag:.1f}°, north={yaw_n:.1f}°")

    # --------------------------------------------------------------------------
    # T06: Rest-Only Gyro Reset with 40ms Lag & Non-Zero start_heading
    # --------------------------------------------------------------------------
    prep()
    SIM.yaw_ccw_deg = 55.0
    SIM.gyro_reset_delay_ms = 40
    h0 = await lib.init_run("T06_GYRO", start_heading=60.0)
    check("T06", "Rest-only gyro reset handles 40ms firmware lag & start_heading=60°",
          abs(h0 - 60.0) < 0.1 and abs(lib.get_yaw() - 60.0) < 0.5 and lib.RUN_STATE["fail_count"] == 0,
          f"yaw={lib.get_yaw():.2f}°")

    # --------------------------------------------------------------------------
    # T07: CW-Positive PD gyro_drive Forward & Reverse Disturbance Rejection
    # --------------------------------------------------------------------------
    prep()
    await lib.init_run("T07_DRIVE")
    SIM.yaw_ccw_deg = -6.0
    ok_f = await lib.gyro_drive(12.0, 0.0, max_speed=560)
    x_f, yaw_f = SIM.x_in, lib.get_yaw()
    SIM.yaw_ccw_deg = 6.0
    ok_r = await lib.gyro_drive(-6.0, 0.0, max_speed=360)
    x_r, yaw_r = SIM.x_in, lib.get_yaw()
    check("T07", "CW-positive gyro_drive corrects ±6° disturbance in forward & reverse",
          ok_f and ok_r and abs(x_f - 12.0) < 0.25 and abs(x_r - 6.0) < 0.25
          and abs(yaw_f) < 1.5 and abs(yaw_r) < 1.5,
          f"fwd=({x_f:.2f}in,{yaw_f:.2f}°), rev=({x_r:.2f}in,{yaw_r:.2f}°)")

    # --------------------------------------------------------------------------
    # T08: M06 Slow-Speed Exemption Inside gyro_drive (GENTLE_SPEED=130 < 140!)
    # --------------------------------------------------------------------------
    prep()
    await lib.init_run("T08_M06_SLOW")
    ok_m06 = await lib.gyro_drive(3.0, 0.0, max_speed=lib.GENTLE_SPEED)
    max_v_m06 = SIM.max_drive_vel_seen
    check("T08", "gyro_drive honors M06 GENTLE_SPEED=130 without overriding to MIN_DRIVE_SPEED=140",
          ok_m06 and (max_v_m06 <= 130.1) and abs(SIM.x_in - 3.0) < 0.2 and lib.RUN_STATE["fail_count"] == 0,
          f"max_vel={max_v_m06:.1f}, dist={SIM.x_in:.2f}in")

    # --------------------------------------------------------------------------
    # T09: Geometry-Scaled turn_to Cap (TRACK_WIDTH_IN) + Dual Watchdogs
    # --------------------------------------------------------------------------
    prep()
    await lib.init_run("T09_TURN_CAP")
    exp_90 = lib.expected_turn_wheel_deg(90.0)
    # Verify 90° pivot needs ~184.7° wheel rotation and clean 90° turn passes easily!
    ok_90 = await lib.turn_to(90.0)
    # Jammed timeout watchdog
    SIM.chassis_stalled = True
    ok_to = await lib.turn_to(180.0, timeout_ms=300)
    # Frozen gyro rotational cap watchdog
    SIM.chassis_stalled = False
    SIM.gyro_frozen = True
    ok_cap = await lib.turn_to(180.0, timeout_ms=8000)
    check("T09", "turn_to geometry cap (~185°/90° turn) passes clean turn & catches stall/spin",
          (180.0 < exp_90 < 190.0) and ok_90 and (not ok_to) and (not ok_cap)
          and lib.RUN_STATE["fails"] == ["TURN_TO", "TURN_TO"],
          f"exp_wheel_90={exp_90:.1f}°, fails={lib.RUN_STATE['fails']}")

    # --------------------------------------------------------------------------
    # T10: gyro_drive Timeout Watchdog When Jammed
    # --------------------------------------------------------------------------
    prep()
    await lib.init_run("T10_DRIVE_TO")
    SIM.chassis_stalled = True
    ok_dto = await lib.gyro_drive(10.0, 0.0, timeout_ms=400)
    check("T10", "gyro_drive timeout watchdog exits cleanly & logs DRIVE_TO",
          (not ok_dto) and ("DRIVE_TO" in lib.RUN_STATE["fails"]),
          f"fails={lib.RUN_STATE['fails']}")

    # --------------------------------------------------------------------------
    # T11: TimeDebouncer & Decoupled HysteresisDebouncer (No Mid-Gray False Trigger)
    # --------------------------------------------------------------------------
    prep()
    hdb = lib.HysteresisDebouncer(lib.DEFAULT_LEFT_CAL, debounce_ms=15, min_samples=2)
    a1 = hdb.update(28, 0)
    a2 = hdb.update(48, 10)
    a3 = hdb.update(48, 25)  # Must remain False!
    b1 = hdb.update(20, 30)
    b2 = hdb.update(18, 40)
    b3 = hdb.update(15, 50)  # Latches True
    c1 = hdb.update(46, 60)
    c2 = hdb.update(46, 80)  # Stays True
    d1 = hdb.update(55, 90)
    d2 = hdb.update(58, 110) # Clears False
    check("T11", "Decoupled HysteresisDebouncer rejects speck+mid-gray & holds cleanly",
          (a1, a2, a3) == (False, False, False)
          and (b1, b2, b3) == (False, False, True)
          and (c1, c2) == (True, True)
          and (d1, d2) == (True, False))

    # --------------------------------------------------------------------------
    # T12: Median Glare Rejection
    # --------------------------------------------------------------------------
    prep()
    SIM.color_queues["E"] = [99, 14, 15]
    med_c = lib.read_reflection_median("E", samples=3)
    check("T12", "Median reflection glare rejection", med_c == 15, f"color={med_c}")

    # --------------------------------------------------------------------------
    # T13: drive_until_line White->Black Gating Rejects Glare & Speck+Mid-Gray
    # --------------------------------------------------------------------------
    prep()
    await lib.init_run("T13_GLARE")
    SIM.color_queues["E"] = [92, 92, 92] + [12] * 90
    f_glare = await lib.drive_until_line(0.0, sensor_port="E", max_inches=1.5)
    prep()
    await lib.init_run("T13_MIDGRAY")
    SIM.color_queues["E"] = [90] * 12 + [25, 25, 25] + [46] * 90
    f_mid = await lib.drive_until_line(0.0, sensor_port="E", max_inches=1.5)
    prep()
    await lib.init_run("T13_REAL")
    SIM.color_queues["E"] = [45] * 6 + [90] * 15 + [12] * 21
    f_real = await lib.drive_until_line(0.0, sensor_port="E", max_inches=4.0)
    check("T13", "drive_until_line rejects glare & speck+mid-gray, catches genuine line",
          (not f_glare) and (not f_mid) and f_real,
          f"glare={f_glare}, midgray={f_mid}, real={f_real}")

    # --------------------------------------------------------------------------
    # T14: Dynamic Velocity-Proportional Stall Math (100, 130, 200 deg/s)
    # --------------------------------------------------------------------------
    prep()
    await lib.init_run("T14_OPEN130")
    hit_open = await lib.drive_until_stall(0.0, speed=130, max_inches=4.0)
    x_open = SIM.x_in
    prep()
    await lib.init_run("T14_HIT130")
    SIM.wall_at_in = 2.5
    hit_130 = await lib.drive_until_stall(0.0, speed=130, max_inches=6.0)
    x_130 = SIM.x_in
    prep()
    await lib.init_run("T14_HIT100")
    SIM.wall_at_in = 2.0
    hit_100 = await lib.drive_until_stall(0.0, speed=100, max_inches=5.0)
    x_100 = SIM.x_in
    check("T14", "Dynamic stall math: 0 false stalls at 130 open mat + clean hits at 130 & 100",
          (not hit_open) and abs(x_open - 4.0) < 0.2 and hit_130 and abs(x_130 - 2.5) < 0.2
          and hit_100 and abs(x_100 - 2.0) < 0.2,
          f"open={x_open:.2f}in, hit130={x_130:.2f}in, hit100={x_100:.2f}in")

    # --------------------------------------------------------------------------
    # T15: motor_pair <-> Individual Ownership Handoff & Pass-2 Failure Guard
    # --------------------------------------------------------------------------
    prep()
    await lib.init_run("T15_OWN")
    SIM.color_fn = diag_mat
    SIM.ownership_log.clear()
    await lib.line_square(coarse_speed=130, fine_speed=45, max_inches=6.0, two_pass=True, reset_gyro=False)
    first_evt = SIM.ownership_log[0][0]
    last_two = [e[0] for e in SIM.ownership_log[-2:]]
    saw_45 = abs(SIM.min_nonzero_drive_vel_seen - 45.0) < 0.1
    # Pass-2 failure preserves prior yaw_origin_deg
    prep()
    await lib.init_run("T15_P2FAIL", start_heading=30.0)
    stuck = {"flag": False}
    def sticky_black(p, x, yaw_cw, tick):
        if stuck["flag"]:
            return 10
        if 1.0 <= x < 2.0:
            return 90
        if x >= 2.0:
            stuck["flag"] = True
            return 10
        return 45
    SIM.color_fn = sticky_black
    ok_p2 = await lib.line_square(max_inches=6.0, two_pass=True, reset_gyro=True, line_heading_deg=0.0)
    check("T15", "Ownership handoff clean, 45 deg/s exempt, Pass-2 fail preserves yaw_origin",
          first_evt == "pair_stop" and last_two == ["ind_stop", "ind_stop"] and saw_45
          and (not ok_p2) and ("SQ_P2_TO" in lib.RUN_STATE["fails"])
          and lib.RUN_STATE["yaw_origin_deg"] == 30.0,
          f"first={first_evt}, last={last_two}, origin={lib.RUN_STATE['yaw_origin_deg']}")

    # --------------------------------------------------------------------------
    # T16: Independent Two-Wheel wall_square at 130 deg/s
    # --------------------------------------------------------------------------
    prep()
    await lib.init_run("T16_WALLSQ")
    SIM.yaw_ccw_deg = 8.0
    SIM.wheel_stall_at_in = {"A": 1.2, "C": 1.8}
    ok_ws = await lib.wall_square(direction=-1, speed=130, max_inches=5.0, reset_gyro=True, wall_heading_deg=0.0)
    check("T16", "wall_square halts left/right independently at 130 deg/s & zeroes yaw",
          ok_ws and abs(lib.get_yaw()) < 0.5 and lib.RUN_STATE["fail_count"] == 0,
          f"yaw={lib.get_yaw():.2f}°")

    # --------------------------------------------------------------------------
    # T17: AttachmentTask Deceleration-Zone Guard (No False Stall During Braking!)
    # --------------------------------------------------------------------------
    prep()
    await lib.init_run("T17_DECEL_GUARD")
    arm = lib.AttachmentTask("D", 360, speed=650)
    await lib.gyro_drive(8.0, 0.0, max_speed=400, bg_task=arm)
    ok_arm = await arm.finish()
    final_d_pos = SIM.motors["D"]["pos"]
    # Also verify jam INSIDE deceleration zone (at 348°, 12° short) is caught by timeout_ms!
    prep()
    await lib.init_run("T17_DECEL_JAM")
    SIM.motors["D"]["jam_at_pos"] = 348.0
    ok_djam = await lib.safe_attachment("D", 360, speed=650, timeout_ms=1000)
    check("T17", "AttachmentTask decel-zone guard prevents braking false stall; timeout catches late jam",
          ok_arm and (final_d_pos == 360.0) and (not ok_djam) and ("ATT_TO" in lib.RUN_STATE["fails"]),
          f"clean_pos={final_d_pos}°, late_jam_fails={lib.RUN_STATE['fails']}")

    # --------------------------------------------------------------------------
    # T18: AttachmentTask Slow Move (100 deg/s), Expect Stall, & Mid-Stroke Jam
    # --------------------------------------------------------------------------
    prep()
    await lib.init_run("T18_ATT_MODES")
    ok_slow = await lib.safe_attachment("D", 120, speed=100, timeout_ms=2500)
    SIM.motors["B"]["jammed"] = True
    ok_hs = await lib.safe_attachment("B", -180, speed=400, stall_ms=80, expect_stall=True)
    fails_after_hs = lib.RUN_STATE["fail_count"]
    ok_jam = await lib.safe_attachment("B", 180, speed=400, stall_ms=80, expect_stall=False)
    check("T18", "AttachmentTask: 100 deg/s clean, expect_stall=True 0 fails, jam->ATT_STALL",
          ok_slow and ok_hs and (fails_after_hs == 0) and (not ok_jam)
          and ("ATT_STALL" in lib.RUN_STATE["fails"]),
          f"slow={ok_slow}, hardstop={ok_hs}, jam_caught={not ok_jam}")

    # --------------------------------------------------------------------------
    # T19: Run 0 Pre-Match Two-Tap Calibration (Independent E/F + 'X' on Fail)
    # --------------------------------------------------------------------------
    prep()
    SIM.button_script = [
        (60, "RIGHT", True), (100, "RIGHT", False),
        (400, "RIGHT", True), (440, "RIGHT", False),
    ]
    SIM.color_fn = lambda p, x, yaw, t: (86 if p == "E" else 94) if SIM.clock.now_ms < 350 else (10 if p == "E" else 16)
    ok_cal = await lib.run_0_calibrate()
    per_sensor_ok = (lib.CAL["left"]["white"] == 86 and lib.CAL["right"]["white"] == 94
                     and lib.CAL["left"]["black"] == 10 and lib.CAL["right"]["black"] == 16)
    yes_img = ("image", "IMAGE_YES") in SIM.matrix_history
    prep()
    SIM.button_script = [
        (60, "RIGHT", True), (100, "RIGHT", False),
        (400, "RIGHT", True), (440, "RIGHT", False),
    ]
    SIM.color_values = {"E": 45, "F": 48}
    bad_cal = await lib.run_0_calibrate()
    x_img = ("image", "IMAGE_NO") in SIM.matrix_history
    defaults_ok = (lib.CAL["left"]["white"] == lib.DEFAULT_LEFT_WHITE
                   and lib.CAL["right"]["black"] == lib.DEFAULT_RIGHT_BLACK)
    check("T19", "Run 0 Two-Tap computes independent E/F & shows 'X' + defaults on fail",
          ok_cal and per_sensor_ok and yes_img and (not bad_cal) and x_img and defaults_ok,
          f"L={lib.CAL['left']['white']}/{lib.CAL['left']['black']}, x_img={x_img}")

    # --------------------------------------------------------------------------
    # T20: finish_run Per-Port Attachment HOLD Default vs Explicit COAST & Final Run
    # --------------------------------------------------------------------------
    prep()
    await lib.init_run("T20_DEFAULT_HOLD")
    await lib.finish_run(is_final_run=False)
    def_ok = (
        SIM.motors["A"]["stop_mode"] == motor.COAST
        and SIM.motors["C"]["stop_mode"] == motor.COAST
        and SIM.motors["B"]["stop_mode"] == motor.HOLD
        and SIM.motors["D"]["stop_mode"] == motor.HOLD
    )
    # Explicit COAST on Port B only
    await lib.finish_run(is_final_run=False, att_b_stop=motor.COAST, att_d_stop=motor.HOLD)
    opt_ok = (
        SIM.motors["B"]["stop_mode"] == motor.COAST
        and SIM.motors["D"]["stop_mode"] == motor.HOLD
    )
    # Final run holds all 4 motors regardless of att_b_stop + displays fail count
    SIM.matrix_history.clear()
    await lib.init_run("T20_FINAL")
    lib.record_fail("E1")
    lib.record_fail("E2")
    await lib.finish_run(is_final_run=True, att_b_stop=motor.COAST)
    final_ok = all(SIM.motors[p]["stop_mode"] == motor.HOLD for p in ("A", "B", "C", "D"))
    showed_2 = ("write", "2") in SIM.matrix_history
    check("T20", "finish_run defaults drive=COAST, attachments=HOLD; supports per-port COAST & final HOLD",
          def_ok and opt_ok and final_ok and showed_2,
          f"def={def_ok}, opt={opt_ok}, final={final_ok}")

    # --------------------------------------------------------------------------
    # T21: Three-Layer Interchangeable Dock Dispatch (Approach + DOCK_MAP + M15 Bonus)
    # --------------------------------------------------------------------------
    prep()
    await lib.init_run("T21_DOCK")
    r_f = await lib.run_dock("farm", 0.0)
    r_c = await lib.run_dock("city", 0.0)
    r_m = await lib.run_dock("mine", 0.0)
    # Swap M15 to mine and city to confirm dock-specific Environmental Bonus updates
    lib.DOCK_MAP["mine"] = "M15"
    r_m15_mine = await lib.run_dock("mine", 0.0)
    lib.DOCK_MAP["city"] = "M15"
    r_m15_city = await lib.run_dock("city", 0.0)
    r_bad = await lib.run_dock("unknown", 0.0)
    check("T21", "Three-layer dock dispatch routes M13/M14/M15 & updates M15 bonus by dock",
          r_f == ("M15", "farm", "compost_hatch")
          and r_c == ("M14", "city", "seeds")
          and r_m == ("M13", "mine", "keystone")
          and r_m15_mine == ("M15", "mine", "nesting_canopy")
          and r_m15_city == ("M15", "city", "garden_skylight")
          and r_bad is None and "DOCK_CFG" in lib.RUN_STATE["fails"],
          f"farm={r_f[2]}, mine={r_m15_mine[2]}, city={r_m15_city[2]}")

    # --------------------------------------------------------------------------
    # T22: Variable GC Jitter Resilience with Retuned Time-Scaled Kd Gains
    # --------------------------------------------------------------------------
    prep()
    await lib.init_run("T22_JITTER")
    SIM.jitter_queue_ms = [0, 20, 5, 35, 0, 15, 25, 0, 30, 10] * 12
    ok_jt = await lib.turn_to(90.0)
    yaw_jt = lib.get_yaw()
    SIM.jitter_queue_ms = [15, 0, 25, 10, 35, 0, 20] * 12
    ok_jd = await lib.gyro_drive(10.0, 90.0, max_speed=450)
    x_jd, yaw_jd = SIM.x_in, lib.get_yaw()
    check("T22", "Retuned dt_ms PD & settling stay accurate under 15-35ms GC jitter",
          ok_jt and ok_jd and abs(yaw_jt - 90.0) <= 1.2 and abs(x_jd - 10.0) < 0.35
          and abs(yaw_jd - 90.0) <= 1.5 and lib.RUN_STATE["fail_count"] == 0,
          f"turn_yaw={yaw_jt:.2f}°, drive=({x_jd:.2f}in,{yaw_jd:.2f}°)")

    # --------------------------------------------------------------------------
    # T23: Stubs never report success; unstable hub is flagged; bad read resets debounce
    # --------------------------------------------------------------------------
    prep()
    await lib.init_run("T23_GUARDS")
    await lib.run_dock("farm", 0.0)
    stub_flagged = "NOT_IMPL" in lib.RUN_STATE["fails"]
    prep()
    SIM.gyro_stable = False
    await lib.init_run("T23_MOVING")
    moving_flagged = "GYRO_MOVING" in lib.RUN_STATE["fails"]
    SIM.gyro_stable = True
    hdb = lib.HysteresisDebouncer(lib.DEFAULT_LEFT_CAL, debounce_ms=15, min_samples=2)
    hdb.update(10, 0)
    hdb.update(-1, 10)          # invalid read resets the entry timer
    still_off = hdb.update(10, 20) is False
    check("T23", "Stubs flag NOT_IMPL, unstable hub flags GYRO_MOVING, invalid read resets debounce",
          stub_flagged and moving_flagged and still_off)

    passed = sum(1 for r in results if r[0] == "PASS")
    print("\n============================================================")
    print(f"FINAL RESULT: {passed}/{len(results)} UNIT TESTS PASSED")
    print("============================================================")
    assert passed == len(results), "Some unit tests failed!"


if __name__ == "__main__":
    asyncio.run(run_all_tests())