# ==============================================================================
# FLL 2026-2027 BIOGLOW™ — SPIKE PRIME (v3.6.1) MASTER BASE LIBRARY
# Version: 2026-11-29_v1.3
#
# Built strictly from docs/standards/spike-prime-3-6-1-coding-standard.md:
#- Untethered SPIKE App 3.6.1 (zero `app` imports)
#- Persistent single program with Left/Right Run Selector (Center = E-Stop)
#- Sole CW-positive global heading frame (0°=North, +90°=East, -90°=West)
#- Single unified yaw_origin_deg mechanism (init_run applies MAT_OFFSET_DEG;
#    line_square overwrites with segment heading — zero redundant helpers)
#- Millisecond-scaled (time.ticks_diff) PD control with true deg/s Kd gains
#    (starting defaults: DRIVE_KD=0.003, TURN_KD=0.025)
#- Decoupled HysteresisDebouncer (zero mid-gray false triggers)
#- Velocity-proportional dynamic stall detection (35% over 25ms window)
#- Firmware-terminated parallel AttachmentTask with deceleration-zone stall
#    guard (zero false stalls during final firmware braking; timeout active)
#- Scoped speed floor exemptions (GENTLE_SPEED/M06, squaring, stall crawls)
#- Explicit motor_pair <-> individual motor.run ownership handoff
#- Per-port attachment HOLD/COAST in finish_run() (attachments default HOLD)
#- Single proven pre-match two-tap Rule 10 calibration (no sweep code path)
#- Three-layer Interchangeable Dock dispatcher (approach + DOCK_MAP + scorer)
#- Built-in bench_check_cw_sign() helper to verify CW sign before first run
# ==============================================================================

from hub import port, motion_sensor, light_matrix, light, button, sound
import color
import color_sensor
import motor
import motor_pair
import runloop
import time


# ==============================================================================
# 1. CENTRALIZED CONFIGURATION & TUNING CONSTANTS (Single Source of Truth)
#    Rule: Change ONE constant at a time; save a dated backup after clean runs.
# ==============================================================================
VERSION = "2026-11-29_v1.3"
PI = 3.14159265

# --- Hardware Ports (Rule 3: 4 Motors Max + 2 Color Sensors) ---
LEFT_MOTOR = port.A
RIGHT_MOTOR = port.C
ATTACHMENT_B = port.B
ATTACHMENT_D = port.D
LEFT_COLOR = port.E
RIGHT_COLOR = port.F

# Individual wheel forward signs (used by line_square & wall_square)
LEFT_FWD = -1
RIGHT_FWD = 1

# --- Physical Geometry & Table Offsets (Update from Home-Mat Baseline Test) ---
# Set CONSTANTS_VERIFIED = True only after every value marked "measure" below has
# been measured on the robot and mat (docs/testing/home-mat-baseline-test-guide.md).
CONSTANTS_VERIFIED = False
WHEEL_CIRCUMFERENCE_IN = 10.875# Measured: 54.375 in / 5 rotations (Baseline Test 3)
TRACK_WIDTH_IN = 4.46        # Measured: 1405 wheel deg over 1090 true deg (Baseline Test 4)
# MAT_OFFSET_DEG: robot's measured CW skew from true mat North when seated in jig
# (+2.5 means robot starts aimed 2.5° CW/right of North).
MAT_OFFSET_DEG = 0.0        # measure in the launch jig
GYRO_SCALE = 1.0093            # Measured: 1090 / 1080 (Baseline Test 4, robot 10 deg over)

# --- Known BIOGLOW™ Navigation Line Headings (CW-Positive Global Frame) ---
# Definition: robot's global CW heading when both color sensors are squared
# perpendicular to that segment, facing the direction of Pass-1 travel.
# (Neither L-line on BIOGLOW has a vertical ±90° leg; measure angled legs on mat.)
HORIZ_LINE_NORTH_DEG = 0.0        # Top-Left / Top-Right L horizontal leg (Northbound)
HORIZ_LINE_SOUTH_DEG = 180.0        # Top-Left / Top-Right L horizontal leg (Southbound)
TOP_LEFT_DIAG_HEADING_DEG = -60.0# Top-Left L angled SW leg (verify on home mat)
TOP_RIGHT_DIAG_HEADING_DEG = 45.0# Top-Right L angled NW leg (verify on home mat)
BOTTOM_DIAG_LINE_HEADING_DEG = 60.0 # Bottom-Center Diagonal (verify on home mat)

# --- Velocity Profiles (deg/s — 20-30% headroom under medium-motor load) ---
SPRINT_SPEED = 560            # Open-mat travel (<=650 deg/s headroom rule)
CRUISE_SPEED = 400            # Mid-field navigation near models
APPROACH_SPEED = 240        # Controlled mission approach
GENTLE_SPEED = 130            # Exempt slow profile: M06 (<=150), M04, soft-stall
MIN_DRIVE_SPEED = 140        # Trapezoidal travel floor (exempt when max_speed < 140)
BREAKAWAY_DRIVE_SPEED = 35    # Static friction floor (update from Baseline Test 1)

MAX_TURN_SPEED = 220        # Controlled pivot turn cap
MIN_TURN_SPEED = 45            # Minimum turn output floor (update from Test 1)

LINE_CATCH_SPEED = 180        # drive_until_line default (exempt)
SQUARE_SPEED = 130            # Pass 1 dual-sensor line catch (exempt)
FINE_SQUARE_SPEED = 45        # Pass 2 reverse edge align (<0.5°, exempt)
FINE_SQUARE_MAX_IN = 2.0    # Pass 2 reverse travel cap
FINE_SQUARE_TIMEOUT_MS = 2200# Pass 2 time cap

ATTACHMENT_SPEED = 650        # Standard motorized attachment speed

# --- Time-Scaled PD Control Gains (Derivative in deg/s via real dt_ms) ---
# Starting values scaled for seconds (tune upward on physical hardware).
DRIVE_KP = 1.6                # Straight tracking proportional gain
DRIVE_KD = 0.003            # Straight tracking derivative (start 0.001-0.005 s)
MAX_STEER = 45                # Hard clamp prevents violent whips into M10

TURN_KP = 4.0                # Pivot turn proportional gain
TURN_KD = 0.025                # Pivot turn derivative (start 0.020-0.040 s)

# --- Dynamic Stall & Debounce Timing Defaults (Milliseconds, Never Raw Ticks) ---
STALL_RATIO = 0.35            # Flag stall below 35% of expected encoder progress
STALL_WINDOW_MS = 25        # Measurement window (avoids 1° encoder quantization)
DEFAULT_DEBOUNCE_MS = 15    # Continuous ms required for sensor transitions
DEFAULT_SETTLE_MS = 15        # Continuous ms inside tolerance to exit turn_to()
DECEL_ZONE_MIN_DEG = 15        # Attachment decel zone: at least this many degrees...
DECEL_ZONE_FRACTION = 0.10    # ...or this fraction of the stroke
TURN_WHEEL_CAP_MARGIN = 2.5    # turn_to wheel-degree cap = this x expected pivot
DRIVE_TIMEOUT_SPEED_FRACTION = 0.45# gyro_drive timeout assumes this share of max_speed
DRIVE_TIMEOUT_MARGIN_MS = 1500    # gyro_drive timeout slack

# --- Per-Sensor Color Defaults & Contrast Sanity Check (Independent E & F) ---
DEFAULT_LEFT_WHITE = 90
DEFAULT_LEFT_BLACK = 12
DEFAULT_RIGHT_WHITE = 90
DEFAULT_RIGHT_BLACK = 12
MIN_CONTRAST_GAP = 30        # Minimum valid (white - black) separation

# Startup selector index (0 = Pre-Match Cal; set to 1 if preferring Run 1 on reboot)
INITIAL_RUN_INDEX = 0


def build_sensor_cal(white_ref, black_ref):
    """Computes dynamic hysteresis thresholds from white & black reference medians."""
    gap = white_ref - black_ref
    if gap < MIN_CONTRAST_GAP:
        return None
    mid = int((white_ref + black_ref) / 2.0)
    return {
        "white": white_ref,
        "black": black_ref,
        "black_enter": int(black_ref + gap * 0.25),# T_black (25%)
        "black_exit": mid,                            # T_mid (50% -> hysteresis)
        "edge_mid": mid,                            # T_mid (Pass 2 fine edge)
        "white_thresh": int(black_ref + gap * 0.75),# T_white (75%)
    }


DEFAULT_LEFT_CAL = build_sensor_cal(DEFAULT_LEFT_WHITE, DEFAULT_LEFT_BLACK)
DEFAULT_RIGHT_CAL = build_sensor_cal(DEFAULT_RIGHT_WHITE, DEFAULT_RIGHT_BLACK)

# Persistent in-RAM calibration (survives across runs while program stays open)
CAL = {
    "left": dict(DEFAULT_LEFT_CAL),
    "right": dict(DEFAULT_RIGHT_CAL),
    "calibrated": False,
}

# Interchangeable Model Dock Dispatch Mapping (edit once before match)
# Values: "M13" (Keystone Species), "M14" (Seeds of Renewal), "M15" (Biocentric Architecture)
DOCK_MAP = {
    "farm": "M15",
    "city": "M14",
    "mine": "M13",
}

M15_BONUS_BY_DOCK = {
    "mine": "nesting_canopy",
    "city": "garden_skylight",
    "farm": "compost_hatch",
}

# Per-run verification & unified global yaw origin tracker
RUN_STATE = {
    "name": "",
    "fail_count": 0,
    "fails": [],
    "yaw_origin_deg": 0.0,    # Sole heading offset mechanism (MAT_OFFSET or line heading)
}


# ==============================================================================
# 2. UTILITY, TIMING & DIAGNOSTIC HELPERS
# ==============================================================================
def clamp(val, lo, hi):
    if val < lo:
        return lo
    if val > hi:
        return hi
    return val


def wrap_angle(deg):
    """Normalizes any angle into [-180.0, +180.0) degrees."""
    return ((deg + 180.0) % 360.0) - 180.0


def inches_to_deg(inches):
    return (abs(inches) / WHEEL_CIRCUMFERENCE_IN) * 360.0


def expected_turn_wheel_deg(delta_heading_deg):
    """Wheel degrees required per wheel for an in-place pivot of delta_heading_deg."""
    wheel_per_robot_deg = (PI * TRACK_WIDTH_IN) / WHEEL_CIRCUMFERENCE_IN
    return abs(delta_heading_deg) * wheel_per_robot_deg


def stall_min_progress_deg(speed_dps, dt_ms, stall_ratio=STALL_RATIO):
    """Dynamic stall threshold: fraction of expected encoder progress over dt_ms."""
    expected = abs(speed_dps) * (dt_ms / 1000.0)
    return max(1.0, stall_ratio * expected)


def reset_run_stats(run_name):
    RUN_STATE["name"] = run_name
    RUN_STATE["fail_count"] = 0
    RUN_STATE["fails"] = []
    RUN_STATE["yaw_origin_deg"] = 0.0


def record_fail(code):
    """Logs a watchdog timeout or verification failure for Light Matrix display."""
    RUN_STATE["fail_count"] += 1
    RUN_STATE["fails"].append(code)
    print("[FAIL #{}] {}: {}".format(RUN_STATE["fail_count"], RUN_STATE["name"], code))


async def wait_button_release():
    """Waits for buttons to release so hands never bump the robot during init."""
    while button.pressed(button.LEFT) or button.pressed(button.RIGHT):
        await runloop.sleep_ms(10)
    await runloop.sleep_ms(120)


async def show_run_result():
    """
    Displays control-loop execution health on the 5x5 Light Matrix.
    NOTE: Checkmark/0 confirms zero watchdogs, jams, or timeouts triggered;
        physical mission scoring still requires visual confirmation.
    """
    fails = RUN_STATE["fail_count"]
    if fails == 0:
        light.color(light.POWER, color.GREEN)
        light_matrix.show_image(light_matrix.IMAGE_YES)
        await sound.beep(880, 90)
        await sound.beep(1175, 110)
        print("[LOOP OK] {} finished with 0 watchdog failures (verify score visually).".format(
            RUN_STATE["name"]
        ))
    else:
        light.color(light.POWER, color.RED)
        code_char = str(fails) if fails <= 9 else "!"
        light_matrix.write(code_char)
        await sound.beep(260, 260)
        print("[WARN] {} finished with {} loop failure(s): {}".format(
            RUN_STATE["name"], fails, RUN_STATE["fails"]
        ))
    await runloop.sleep_ms(900)


# ==============================================================================
# 3. CW-POSITIVE GYRO, UNIFIED YAW ORIGIN & MANDATORY SIGN BENCH CHECK
#    Sole Convention: CW / Right = positive (+90° = East, -90° = West, 0° = North)
# ==============================================================================
def raw_cw_yaw():
    """Converts native SPIKE CCW-positive tilt_angles()[0] to CW-positive degrees."""
    return -(motion_sensor.tilt_angles()[0] * 0.1) * GYRO_SCALE


def get_yaw():
    """Returns global CW-positive heading in [-180.0, +180.0) degrees."""
    return wrap_angle(raw_cw_yaw() + RUN_STATE["yaw_origin_deg"])


def angle_error(target, current):
    """Shortest signed CW-positive angular error in [-180.0, +180.0) degrees."""
    return ((target - current + 180.0) % 360.0) - 180.0


async def safe_reset_yaw(heading_deg=0.0, settle_ms=60):
    """
    Zeroes hardware yaw ONLY while robot is completely still, verifies reset
    against raw_cw_yaw(), and stores heading_deg as the sole yaw_origin_deg.
    """
    motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)
    motion_sensor.set_yaw_face(motion_sensor.TOP)
    await runloop.until(motion_sensor.stable, timeout=1200)
    if not motion_sensor.stable():
        record_fail("GYRO_MOVING")
    await runloop.sleep_ms(settle_ms)

    motion_sensor.reset_yaw(0)
    t0 = time.ticks_ms()
    while abs(raw_cw_yaw()) > 0.5 and time.ticks_diff(time.ticks_ms(), t0) < 250:
        await runloop.sleep_ms(5)

    if abs(raw_cw_yaw()) > 0.5:
        record_fail("GYRO_RST")

    RUN_STATE["yaw_origin_deg"] = wrap_angle(heading_deg)
    await runloop.sleep_ms(40)


async def bench_check_cw_sign(pulse_ms=500, speed=120):
    """
    Mandatory 30-second hardware sign bench check before trusting CW-positive PD:
    1. Zeroes gyro at rest.
    2. Pulses motor_pair.move(PAIR_1, +100, velocity=120) for 500ms.
    3. Confirms raw_cw_yaw() > +5.0° (confirm visually that robot turned CW!).
    """
    reset_run_stats("BENCH_CW_SIGN")
    await safe_reset_yaw(heading_deg=0.0)
    motor_pair.move(motor_pair.PAIR_1, 100, velocity=speed)
    await runloop.sleep_ms(pulse_ms)
    motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)
    await runloop.sleep_ms(80)

    delta_cw = raw_cw_yaw()
    motor_pair.stop(motor_pair.PAIR_1, stop=motor.COAST)
    ok = delta_cw > 5.0
    if ok:
        print("[BENCH PASS] steering=+100 produced CW yaw = +{:.1f} deg (verify robot turned RIGHT).".format(delta_cw))
    else:
        record_fail("SIGN_INV")
        print("[BENCH FAIL] Expected positive CW yaw > +5 deg, got {:.1f} deg! Fix motor pairing or yaw face.".format(delta_cw))
    return ok


# ==============================================================================
# 4. FILTERED SENSORS & DECOUPLED HYSTERESIS / DEBOUNCE STATE MACHINES
# ==============================================================================
def get_cal(c_port):
    return CAL["left"] if c_port == LEFT_COLOR else CAL["right"]


def read_reflection_median(c_port, samples=3):
    """Returns median of 3-5 reflection readings to reject single-tick glare spikes."""
    vals = []
    for _ in range(samples):
        try:
            r = color_sensor.reflection(c_port)
            if 0 <= r <= 100:
                vals.append(r)
        except Exception:
            pass
    if not vals:
        return -1
    vals.sort()
    return vals[len(vals) // 2]


class TimeDebouncer:
    """
    Requires a boolean condition to hold continuously for BOTH debounce_ms
    and min_samples (prevents a single GC-delayed tick from falsely confirming).
    """

    def __init__(self, debounce_ms=DEFAULT_DEBOUNCE_MS, min_samples=2):
        self.debounce_ms = debounce_ms
        self.min_samples = min_samples
        self.start_ms = None
        self.count = 0

    def reset(self):
        self.start_ms = None
        self.count = 0

    def update(self, cond, now_ms):
        if cond:
            if self.start_ms is None:
                self.start_ms = now_ms
                self.count = 1
            else:
                self.count += 1
            if (self.count >= self.min_samples and
                    time.ticks_diff(now_ms, self.start_ms) >= self.debounce_ms):
                return True
        else:
            self.start_ms = None
            self.count = 0
        return False


class HysteresisDebouncer:
    """
    Decoupled Schmitt-trigger hysteresis + millisecond debouncer.
    - When state is False: ONLY samples <= black_enter advance the entry timer.
        Any mid-gray reading (> black_enter) immediately resets entry debounce.
    - When state is True:ONLY samples >= black_exit advance the exit timer.
        Mid-gray readings (< black_exit) never cause flicker off black.
    """

    def __init__(self, cal, debounce_ms=DEFAULT_DEBOUNCE_MS, min_samples=2):
        self.enter_thresh = cal["black_enter"]
        self.exit_thresh = cal["black_exit"]
        self.state = False
        self._enter_db = TimeDebouncer(debounce_ms=debounce_ms, min_samples=min_samples)
        self._exit_db = TimeDebouncer(debounce_ms=debounce_ms, min_samples=min_samples)

    def update(self, ref, now_ms):
        if ref < 0:# invalid reading breaks any debounce in progress
            self._enter_db.reset()
            self._exit_db.reset()
            return self.state

        if not self.state:
            if self._enter_db.update(ref <= self.enter_thresh, now_ms):
                self.state = True
                self._enter_db.reset()
                self._exit_db.reset()
        else:
            if self._exit_db.update(ref >= self.exit_thresh, now_ms):
                self.state = False
                self._enter_db.reset()
                self._exit_db.reset()

        return self.state


# ==============================================================================
# 5. EXPLICIT DRIVETRAIN OWNERSHIP HANDOFF & FIRMWARE-TERMINATED ATTACHMENTS
# ==============================================================================
def _acquire_individual_drive():
    """Hands drivetrain cleanly from motor_pair to individual motor.run() control."""
    motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)


def _release_individual_drive():
    """Halts both individual wheels cleanly before returning control to motor_pair."""
    motor.stop(LEFT_MOTOR, stop=motor.HOLD)
    motor.stop(RIGHT_MOTOR, stop=motor.HOLD)


class AttachmentTask:
    """
    Firmware-terminated, stall- and timeout-protected attachment controller.
    Uses non-awaited motor.run_for_degrees() so SPIKE 3.6.1 firmware performs
    exact 1kHz deceleration without Python poll overshoot, while step() acts as
    a velocity-proportional jam and timeout watchdog during parallel drives.

    Deceleration-Zone Guard:
    When expect_stall=False, stall checks pause inside the final decel_zone_deg
    (default max(15°, 10% of target)) so firmware's intentional braking ramp
    never triggers a false ATT_STALL; timeout_ms stays active the entire time.
    """

    def __init__(self, m_port, degrees, speed=ATTACHMENT_SPEED, timeout_ms=1500,
                stall_ms=90, grace_ms=120, stall_ratio=STALL_RATIO,
                decel_zone_deg=None, pos_tolerance_deg=3,
                stop_action=motor.HOLD, expect_stall=False):
        self.port = m_port
        self.signed_degrees = int(degrees)
        self.target = abs(int(degrees))
        self.speed = abs(int(speed))
        self.timeout_ms = timeout_ms
        self.stall_ms = stall_ms
        self.grace_ms = grace_ms
        self.stall_ratio = stall_ratio
        if decel_zone_deg is None:
            self.decel_zone_deg = 0 if expect_stall else max(DECEL_ZONE_MIN_DEG, int(self.target * DECEL_ZONE_FRACTION))
        else:
            self.decel_zone_deg = max(0, int(decel_zone_deg))
        self.pos_tolerance_deg = pos_tolerance_deg
        self.stop_action = stop_action
        self.expect_stall = expect_stall

        self.started = False
        self.done = False
        self.stalled = False
        self.timed_out = False
        self.start_ms = 0
        self.last_check_ms = 0
        self.last_pos = 0
        self.stall_accum_ms = 0

    def start(self):
        if self.started:
            return
        self.started = True
        if self.target == 0:
            self.done = True
            return
        motor.reset_relative_position(self.port, 0)
        now = time.ticks_ms()
        self.start_ms = now
        self.last_check_ms = now
        self.last_pos = 0
        self.stall_accum_ms = 0
        # Dispatches immediately in SPIKE 3.6.1 firmware with exact target braking
        motor.run_for_degrees(
            self.port, self.signed_degrees, self.speed, stop=self.stop_action
        )

    def step(self):
        """Monitors firmware execution for completion, jam, or timeout."""
        if not self.started:
            self.start()
        if self.done:
            return True

        now = time.ticks_ms()
        pos = abs(motor.relative_position(self.port))
        elapsed = time.ticks_diff(now, self.start_ms)

        # Clean target completion (firmware stopped right at target)
        if pos >= self.target:
            self.done = True
            return True

        # Hard timeout watchdog (stays active even inside deceleration zone)
        if elapsed >= self.timeout_ms:
            motor.stop(self.port, stop=self.stop_action)
            self.done = True
            if pos >= (self.target - self.pos_tolerance_deg):
                return True
            self.timed_out = True
            if not self.expect_stall:
                record_fail("ATT_TO")
            return True

        # Velocity-proportional stall watchdog over STALL_WINDOW_MS
        dt = time.ticks_diff(now, self.last_check_ms)
        if dt >= STALL_WINDOW_MS:
            progress = abs(pos - self.last_pos)
            remaining = self.target - pos

            # Firmware finished within tolerance band (settled without overshoot)
            if pos >= (self.target - self.pos_tolerance_deg) and progress < 1:
                self.done = True
                return True

            # Skip stall check during final firmware deceleration ramp
            if elapsed > self.grace_ms and remaining > self.decel_zone_deg:
                min_prog = stall_min_progress_deg(self.speed, dt, self.stall_ratio)
                if progress < min_prog:
                    self.stall_accum_ms += dt
                    if self.stall_accum_ms >= self.stall_ms:
                        motor.stop(self.port, stop=self.stop_action)
                        self.done = True
                        if pos >= (self.target - self.pos_tolerance_deg):
                            return True
                        self.stalled = True
                        if not self.expect_stall:
                            record_fail("ATT_STALL")
                        return True
                else:
                    self.stall_accum_ms = 0
            else:
                self.stall_accum_ms = 0

            self.last_pos = pos
            self.last_check_ms = now

        return False

    async def finish(self):
        """Joins the attachment task until complete, stalled, or timed out."""
        if not self.started:
            self.start()
        while not self.done:
            self.step()
            await runloop.sleep_ms(5)
        return (not self.timed_out) and (self.expect_stall or not self.stalled)


async def safe_attachment(m_port, degrees, speed=ATTACHMENT_SPEED, timeout_ms=1500,
                        stall_ms=90, stop_action=motor.HOLD, expect_stall=False):
    """Blocking wrapper around AttachmentTask — zero poll overshoot, never hangs."""
    task = AttachmentTask(
        m_port, degrees, speed=speed, timeout_ms=timeout_ms,
        stall_ms=stall_ms, stop_action=stop_action, expect_stall=expect_stall
    )
    return await task.finish()


# ==============================================================================
# 6. CORE MOTION PRIMITIVES (CW-Positive, Real dt_ms, Dual Watchdogs)
# ==============================================================================
async def init_run(run_name, start_heading=0.0, apply_mat_offset=True):
    """
    Standardized run startup:
    1. Resets failure counters & sets LED to Yellow (running).
    2. Zeroes hardware yaw at rest and sets unified yaw_origin_deg to
        start_heading + MAT_OFFSET_DEG (if enabled).
    3. Returns nominal start_heading so first motion corrects any jig skew.
    """
    reset_run_stats(run_name)
    light.color(light.POWER, color.YELLOW)
    true_start = wrap_angle(start_heading + (MAT_OFFSET_DEG if apply_mat_offset else 0.0))
    await safe_reset_yaw(heading_deg=true_start)
    return wrap_angle(start_heading)


async def finish_run(is_final_run=False, release_drive=True,
                    att_b_stop=motor.HOLD, att_d_stop=motor.HOLD):
    """
    Standardized run shutdown:
    - Drive wheels: COAST in Home (release_drive=True) for fast grabs; HOLD on final run.
    - Attachments: default HOLD so raised/loaded arms never drop; pass COAST per port
        only when an unloaded mechanism should relax in Home.
    - Displays control-loop health code on the Light Matrix.
    """
    drive_stop = motor.HOLD if is_final_run else (motor.COAST if release_drive else motor.HOLD)
    motor_pair.stop(motor_pair.PAIR_1, stop=drive_stop)

    for att_port, stop_mode in ((ATTACHMENT_B, att_b_stop), (ATTACHMENT_D, att_d_stop)):
        try:
            motor.stop(att_port, stop=(motor.HOLD if is_final_run else stop_mode))
        except Exception:
            pass

    await show_run_result()


async def gyro_drive(distance_in, target_heading, max_speed=SPRINT_SPEED,
                    stop_action=motor.HOLD, ramp_up_deg=90.0, ramp_down_deg=130.0,
                    timeout_ms=None, bg_task=None):
    """
    CW-positive PD-stabilized straight drive (forward or reverse) using averaged
    encoders, real dt_ms derivative, asymmetric trapezoidal ramping, clamped
    steering, scoped speed floor (exempt for GENTLE_SPEED/M06), and dual watchdogs.
    """
    target_deg = inches_to_deg(distance_in)
    if target_deg < 1.0:
        return True

    direction = 1 if distance_in >= 0 else -1
    max_speed = max(BREAKAWAY_DRIVE_SPEED, abs(max_speed))
    eff_min = min(MIN_DRIVE_SPEED, max_speed)

    if timeout_ms is None:
        timeout_ms = max(2000, int((target_deg / max(BREAKAWAY_DRIVE_SPEED, max_speed * DRIVE_TIMEOUT_SPEED_FRACTION)) * 1000) + DRIVE_TIMEOUT_MARGIN_MS)

    motor.reset_relative_position(LEFT_MOTOR, 0)
    motor.reset_relative_position(RIGHT_MOTOR, 0)

    if bg_task is not None:
        bg_task.start()

    t0 = time.ticks_ms()
    prev_ms = t0
    prev_err = angle_error(target_heading, get_yaw())
    first_tick = True
    ok = True

    while True:
        if bg_task is not None:
            bg_task.step()

        now = time.ticks_ms()
        left_deg = abs(motor.relative_position(LEFT_MOTOR))
        right_deg = abs(motor.relative_position(RIGHT_MOTOR))
        traveled = (left_deg + right_deg) / 2.0

        if traveled >= target_deg:
            break

        if time.ticks_diff(now, t0) >= timeout_ms:
            ok = False
            record_fail("DRIVE_TO")
            break

        remaining = target_deg - traveled
        ramp_up = eff_min + (max_speed - eff_min) * (traveled / ramp_up_deg)
        ramp_down = eff_min + (max_speed - eff_min) * (remaining / ramp_down_deg)
        vel = int(min(max_speed, ramp_up, ramp_down))

        err = angle_error(target_heading, get_yaw())
        dt_ms = max(1, time.ticks_diff(now, prev_ms))
        d_err_dps = 0.0 if first_tick else ((err - prev_err) / (dt_ms / 1000.0))
        first_tick = False
        prev_err = err
        prev_ms = now

        # CW-positive steering: positive err -> CW (+steer) forward, CCW (-steer) reverse
        raw_corr = (err * DRIVE_KP + d_err_dps * DRIVE_KD) * direction
        corr = clamp(int(raw_corr), -MAX_STEER, MAX_STEER)

        motor_pair.move(motor_pair.PAIR_1, corr, velocity=vel * direction)
        await runloop.sleep_ms(5)

    motor_pair.stop(motor_pair.PAIR_1, stop=stop_action)
    return ok


async def turn_to(target_heading, max_speed=MAX_TURN_SPEED, min_speed=MIN_TURN_SPEED,
                tolerance=1.0, settle_ms=DEFAULT_SETTLE_MS, min_settle_samples=2,
                max_wheel_deg=None, timeout_ms=3000):
    """
    CW-positive absolute-heading PD pivot turn:
    - turn_to(+90.0) turns Right (East); turn_to(-90.0) turns Left (West)
    - Real dt_ms derivative damping & millisecond + sample-count settling
    - Dual watchdogs: geometry-scaled rotational max_wheel_deg + timeout_ms
    """
    motor.reset_relative_position(LEFT_MOTOR, 0)
    motor.reset_relative_position(RIGHT_MOTOR, 0)

    init_err = angle_error(target_heading, get_yaw())
    if max_wheel_deg is None:
        max_wheel_deg = max(180.0, expected_turn_wheel_deg(init_err) * TURN_WHEEL_CAP_MARGIN)

    t0 = time.ticks_ms()
    prev_ms = t0
    prev_err = init_err
    first_tick = True
    settle_db = TimeDebouncer(debounce_ms=settle_ms, min_samples=min_settle_samples)
    ok = True

    while True:
        now = time.ticks_ms()
        err = angle_error(target_heading, get_yaw())

        if abs(err) <= tolerance:
            motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)
            if settle_db.update(True, now):
                break
        else:
            settle_db.reset()
            wheel_deg = (abs(motor.relative_position(LEFT_MOTOR)) +
                        abs(motor.relative_position(RIGHT_MOTOR))) / 2.0
            if wheel_deg >= max_wheel_deg or time.ticks_diff(now, t0) >= timeout_ms:
                ok = False
                record_fail("TURN_TO")
                break

            dt_ms = max(1, time.ticks_diff(now, prev_ms))
            d_err_dps = 0.0 if first_tick else ((err - prev_err) / (dt_ms / 1000.0))
            control = (err * TURN_KP) + (d_err_dps * TURN_KD)

            if (control * err) <= 0:
                motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)
            else:
                vel = clamp(int(abs(control)), min_speed, max_speed)
                # CW-positive: err > 0 -> turn Right (+100); err < 0 -> turn Left (-100)
                steering = 100 if err > 0 else -100
                motor_pair.move(motor_pair.PAIR_1, steering, velocity=vel)

        first_tick = False
        prev_err = err
        prev_ms = now
        await runloop.sleep_ms(5)

    motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)
    await runloop.sleep_ms(40)
    return ok


async def drive_until_line(target_heading, sensor_port=LEFT_COLOR, speed=LINE_CATCH_SPEED,
                        max_inches=12.0, direction=1, require_white=True,
                        debounce_ms=DEFAULT_DEBOUNCE_MS, min_samples=2,
                        timeout_ms=4000, stop_action=motor.HOLD):
    """
    White -> Black gated line catch with decoupled HysteresisDebouncer,
    millisecond + sample-count debouncing, and dual distance + time watchdogs.
    Exempt from MIN_DRIVE_SPEED (floored at BREAKAWAY_DRIVE_SPEED).
    """
    cal = get_cal(sensor_port)
    max_deg = inches_to_deg(max_inches)
    speed = max(BREAKAWAY_DRIVE_SPEED, abs(speed))

    motor.reset_relative_position(LEFT_MOTOR, 0)
    motor.reset_relative_position(RIGHT_MOTOR, 0)

    seen_white = not require_white
    white_db = TimeDebouncer(debounce_ms=debounce_ms, min_samples=min_samples)
    black_db = HysteresisDebouncer(cal, debounce_ms=debounce_ms, min_samples=min_samples)

    t0 = time.ticks_ms()
    prev_ms = t0
    prev_err = angle_error(target_heading, get_yaw())
    first_tick = True
    found = False

    while True:
        now = time.ticks_ms()
        ref = read_reflection_median(sensor_port, samples=3)

        if not seen_white:
            if white_db.update(ref >= cal["white_thresh"], now):
                seen_white = True

        if seen_white:
            if black_db.update(ref, now):
                found = True
                break

        traveled = (abs(motor.relative_position(LEFT_MOTOR)) +
                    abs(motor.relative_position(RIGHT_MOTOR))) / 2.0
        if traveled >= max_deg or time.ticks_diff(now, t0) >= timeout_ms:
            record_fail("LINE_MISS")
            break

        err = angle_error(target_heading, get_yaw())
        dt_ms = max(1, time.ticks_diff(now, prev_ms))
        d_err_dps = 0.0 if first_tick else ((err - prev_err) / (dt_ms / 1000.0))
        first_tick = False
        prev_err = err
        prev_ms = now

        corr = clamp(int((err * DRIVE_KP + d_err_dps * DRIVE_KD) * direction), -MAX_STEER, MAX_STEER)
        motor_pair.move(motor_pair.PAIR_1, corr, velocity=speed * direction)
        await runloop.sleep_ms(5)

    motor_pair.stop(motor_pair.PAIR_1, stop=stop_action)
    return found


async def line_square(coarse_speed=SQUARE_SPEED, fine_speed=FINE_SQUARE_SPEED,
                    max_inches=12.0, direction=1, require_white=True,
                    debounce_ms=DEFAULT_DEBOUNCE_MS, min_samples=2,
                    two_pass=True, reset_gyro=True,
                    line_heading_deg=HORIZ_LINE_NORTH_DEG, timeout_ms=4500):
    """
    Two-pass dual-sensor line squaring (Ports E & F):
    - Explicit motor_pair <-> individual motor.run ownership handoff
    - Exempt from MIN_DRIVE_SPEED (floored at BREAKAWAY_DRIVE_SPEED)
    - Decoupled HysteresisDebouncer (no mid-gray false triggers)
    - Overwrites yaw_origin_deg with line_heading_deg on clean completion
        (automatically replacing launch MAT_OFFSET_DEG with exact mat frame)
    """
    l_cal = CAL["left"]
    r_cal = CAL["right"]
    max_deg = inches_to_deg(max_inches)
    coarse_speed = max(BREAKAWAY_DRIVE_SPEED, abs(coarse_speed))
    fine_speed = max(BREAKAWAY_DRIVE_SPEED, abs(fine_speed))

    _acquire_individual_drive()
    motor.reset_relative_position(LEFT_MOTOR, 0)
    motor.reset_relative_position(RIGHT_MOTOR, 0)

    # --- PASS 1: Coarse Catch ---
    l_white = not require_white
    r_white = not require_white
    l_white_db = TimeDebouncer(debounce_ms=debounce_ms, min_samples=min_samples)
    r_white_db = TimeDebouncer(debounce_ms=debounce_ms, min_samples=min_samples)
    l_black_db = HysteresisDebouncer(l_cal, debounce_ms=debounce_ms, min_samples=min_samples)
    r_black_db = HysteresisDebouncer(r_cal, debounce_ms=debounce_ms, min_samples=min_samples)
    l_done = False
    r_done = False

    motor.run(LEFT_MOTOR, coarse_speed * direction * LEFT_FWD)
    motor.run(RIGHT_MOTOR, coarse_speed * direction * RIGHT_FWD)
    t0 = time.ticks_ms()

    while not (l_done and r_done):
        now = time.ticks_ms()
        if not l_done:
            l_ref = read_reflection_median(LEFT_COLOR, samples=3)
            if not l_white and l_white_db.update(l_ref >= l_cal["white_thresh"], now):
                l_white = True
            if l_white and l_black_db.update(l_ref, now):
                motor.stop(LEFT_MOTOR, stop=motor.HOLD)
                l_done = True

        if not r_done:
            r_ref = read_reflection_median(RIGHT_COLOR, samples=3)
            if not r_white and r_white_db.update(r_ref >= r_cal["white_thresh"], now):
                r_white = True
            if r_white and r_black_db.update(r_ref, now):
                motor.stop(RIGHT_MOTOR, stop=motor.HOLD)
                r_done = True

        traveled = (abs(motor.relative_position(LEFT_MOTOR)) +
                    abs(motor.relative_position(RIGHT_MOTOR))) / 2.0
        if traveled >= max_deg or time.ticks_diff(now, t0) >= timeout_ms:
            _release_individual_drive()
            record_fail("SQ_P1_TO")
            return False

        await runloop.sleep_ms(5)

    # --- PASS 2: Fine Reverse Edge Alignment (<0.5° precision) ---
    p2_ok = True
    if two_pass:
        await runloop.sleep_ms(50)
        motor.reset_relative_position(LEFT_MOTOR, 0)
        motor.reset_relative_position(RIGHT_MOTOR, 0)
        fine_max_deg = inches_to_deg(FINE_SQUARE_MAX_IN)

        l_fine_done = False
        r_fine_done = False
        l_edge_db = TimeDebouncer(debounce_ms=debounce_ms, min_samples=min_samples)
        r_edge_db = TimeDebouncer(debounce_ms=debounce_ms, min_samples=min_samples)

        motor.run(LEFT_MOTOR, -fine_speed * direction * LEFT_FWD)
        motor.run(RIGHT_MOTOR, -fine_speed * direction * RIGHT_FWD)
        t1 = time.ticks_ms()

        while not (l_fine_done and r_fine_done):
            now = time.ticks_ms()
            if not l_fine_done:
                if l_edge_db.update(read_reflection_median(LEFT_COLOR, samples=3) >= l_cal["edge_mid"], now):
                    motor.stop(LEFT_MOTOR, stop=motor.HOLD)
                    l_fine_done = True

            if not r_fine_done:
                if r_edge_db.update(read_reflection_median(RIGHT_COLOR, samples=3) >= r_cal["edge_mid"], now):
                    motor.stop(RIGHT_MOTOR, stop=motor.HOLD)
                    r_fine_done = True

            traveled = (abs(motor.relative_position(LEFT_MOTOR)) +
                        abs(motor.relative_position(RIGHT_MOTOR))) / 2.0
            if traveled >= fine_max_deg or time.ticks_diff(now, t1) >= FINE_SQUARE_TIMEOUT_MS:
                _release_individual_drive()
                record_fail("SQ_P2_TO")
                p2_ok = False
                break

            await runloop.sleep_ms(5)

    _release_individual_drive()

    if reset_gyro and p2_ok:
        await safe_reset_yaw(heading_deg=line_heading_deg)

    return p2_ok


async def drive_until_stall(target_heading, speed=GENTLE_SPEED, max_inches=8.0,
                            direction=1, stall_ms=80, grace_ms=150,
                            stall_ratio=STALL_RATIO, timeout_ms=3500,
                            stop_action=motor.HOLD):
    """
    Rule-18-safe velocity-proportional soft-stall contact detector:
    - Exempt from MIN_DRIVE_SPEED (supports 110-200 deg/s crawls cleanly)
    - Evaluates progress over STALL_WINDOW_MS (25ms) against 35% expected progress
    - Dual watchdogs: max_inches + timeout_ms
    - Uses averaged wheel progress, so it detects a flat contact where both
        wheels stop; use wall_square() (per-wheel) to square against a wall.
    """
    max_deg = inches_to_deg(max_inches)
    speed = max(BREAKAWAY_DRIVE_SPEED, abs(speed))

    motor.reset_relative_position(LEFT_MOTOR, 0)
    motor.reset_relative_position(RIGHT_MOTOR, 0)

    t0 = time.ticks_ms()
    prev_ms = t0
    last_check = t0
    last_pos = 0.0
    stalled_accum = 0
    prev_err = angle_error(target_heading, get_yaw())
    first_tick = True
    contact = False

    while True:
        now = time.ticks_ms()
        elapsed = time.ticks_diff(now, t0)
        traveled = (abs(motor.relative_position(LEFT_MOTOR)) +
                    abs(motor.relative_position(RIGHT_MOTOR))) / 2.0

        if traveled >= max_deg or elapsed >= timeout_ms:
            record_fail("STALL_TO")
            break

        win_dt = time.ticks_diff(now, last_check)
        if win_dt >= STALL_WINDOW_MS:
            if elapsed > grace_ms:
                min_prog = stall_min_progress_deg(speed, win_dt, stall_ratio)
                if abs(traveled - last_pos) < min_prog:
                    stalled_accum += win_dt
                    if stalled_accum >= stall_ms:
                        contact = True
                        break
                else:
                    stalled_accum = 0
            last_pos = traveled
            last_check = now

        err = angle_error(target_heading, get_yaw())
        dt_ms = max(1, time.ticks_diff(now, prev_ms))
        d_err_dps = 0.0 if first_tick else ((err - prev_err) / (dt_ms / 1000.0))
        first_tick = False
        prev_err = err
        prev_ms = now

        corr = clamp(int((err * DRIVE_KP + d_err_dps * DRIVE_KD) * direction), -MAX_STEER, MAX_STEER)
        motor_pair.move(motor_pair.PAIR_1, corr, velocity=speed * direction)
        await runloop.sleep_ms(5)

    motor_pair.stop(motor_pair.PAIR_1, stop=stop_action)
    return contact


async def wall_square(direction=-1, speed=GENTLE_SPEED, max_inches=6.0,
                    stall_ms=100, grace_ms=150, stall_ratio=STALL_RATIO,
                    timeout_ms=2500, reset_gyro=True, wall_heading_deg=0.0):
    """
    Squares robot gently against a physical barrier until BOTH wheels stall.
    BIOGLOW Field Note: Valid ONLY on South wall, North shared wall, or outer
    Home walls. West and East mat edges are OPEN storage strips (no wall).
    """
    max_deg = inches_to_deg(max_inches)
    speed = max(BREAKAWAY_DRIVE_SPEED, abs(speed))

    _acquire_individual_drive()
    motor.reset_relative_position(LEFT_MOTOR, 0)
    motor.reset_relative_position(RIGHT_MOTOR, 0)

    motor.run(LEFT_MOTOR, speed * direction * LEFT_FWD)
    motor.run(RIGHT_MOTOR, speed * direction * RIGHT_FWD)

    t0 = time.ticks_ms()
    last_check = t0
    l_last = 0
    r_last = 0
    l_stall = 0
    r_stall = 0
    l_done = False
    r_done = False

    while not (l_done and r_done):
        now = time.ticks_ms()
        elapsed = time.ticks_diff(now, t0)
        l_pos = abs(motor.relative_position(LEFT_MOTOR))
        r_pos = abs(motor.relative_position(RIGHT_MOTOR))

        if ((l_pos + r_pos) / 2.0) >= max_deg or elapsed >= timeout_ms:
            _release_individual_drive()
            record_fail("WALL_SQ_TO")
            return False

        win_dt = time.ticks_diff(now, last_check)
        if win_dt >= STALL_WINDOW_MS:
            if elapsed > grace_ms:
                min_prog = stall_min_progress_deg(speed, win_dt, stall_ratio)
                if not l_done:
                    l_stall = (l_stall + win_dt) if abs(l_pos - l_last) < min_prog else 0
                    if l_stall >= stall_ms:
                        motor.stop(LEFT_MOTOR, stop=motor.HOLD)
                        l_done = True
                if not r_done:
                    r_stall = (r_stall + win_dt) if abs(r_pos - r_last) < min_prog else 0
                    if r_stall >= stall_ms:
                        motor.stop(RIGHT_MOTOR, stop=motor.HOLD)
                        r_done = True
            l_last = l_pos
            r_last = r_pos
            last_check = now

        await runloop.sleep_ms(5)

    _release_individual_drive()

    if reset_gyro:
        await safe_reset_yaw(heading_deg=wall_heading_deg)

    return True


# ==============================================================================
# 7. RUN 0: PRE-MATCH TWO-TAP CALIBRATION (Rule 10 Setup Only — Never Mid-Match)
#    Single proven zero-wheel-motion path. Under Rule 13, if Center is pressed
#    mid-match, per-sensor defaults allow immediate relaunch (~4-6s slot restart).
# ==============================================================================
async def _wait_right_tap(timeout_ms=15000):
    t0 = time.ticks_ms()
    while not button.pressed(button.RIGHT):
        if time.ticks_diff(time.ticks_ms(), t0) >= timeout_ms:
            return False
        await runloop.sleep_ms(20)
    await wait_button_release()
    return True


async def _sample_median_5(c_port):
    """Captures 5 reflection samples (10ms apart) and returns median."""
    vals = []
    for _ in range(5):
        try:
            r = color_sensor.reflection(c_port)
            if 0 <= r <= 100:
                vals.append(r)
        except Exception:
            pass
        await runloop.sleep_ms(10)
    if len(vals) < 3:
        return -1
    vals.sort()
    return vals[len(vals) // 2]


async def _commit_calibration(l_cal, r_cal):
    """Validates independent E & F contrast; displays Checkmark (PASS) or 'X' (FAIL)."""
    if l_cal is not None and r_cal is not None:
        CAL["left"] = l_cal
        CAL["right"] = r_cal
        CAL["calibrated"] = True
        light.color(light.POWER, color.GREEN)
        light_matrix.show_image(light_matrix.IMAGE_YES)
        await sound.beep(880, 100)
        await sound.beep(1175, 140)
        print("CAL OK | L:", l_cal, "| R:", r_cal)
        await runloop.sleep_ms(900)
        return True

    # Failed sanity check: restore independent per-sensor defaults & display 'X'
    CAL["left"] = dict(DEFAULT_LEFT_CAL)
    CAL["right"] = dict(DEFAULT_RIGHT_CAL)
    CAL["calibrated"] = False
    light.color(light.POWER, color.RED)
    light_matrix.show_image(light_matrix.IMAGE_NO)
    await sound.beep(220, 400)
    print("CAL FAIL (per-sensor defaults kept) | L:", l_cal, "R:", r_cal)
    await runloop.sleep_ms(1000)
    return False


async def run_0_calibrate():
    """
    Pre-Match Rule 10 Two-Tap Calibration (~10s during setup, zero wheel motion):
    1. Matrix shows 'W' -> place Ports E & F on WHITE border -> press RIGHT.
    2. Matrix shows 'B' -> place Ports E & F on BLACK core-> press RIGHT.
    3. Independent contrast check (>= 30): Checkmark on PASS, 'X' on FAIL.
    """
    reset_run_stats("RUN_0_CAL")
    light.color(light.POWER, color.YELLOW)

    light_matrix.write("W")
    await sound.beep(784, 80)
    if not await _wait_right_tap():
        return await _commit_calibration(None, None)
    l_white = await _sample_median_5(LEFT_COLOR)
    r_white = await _sample_median_5(RIGHT_COLOR)

    light_matrix.write("B")
    await sound.beep(523, 80)
    if not await _wait_right_tap():
        return await _commit_calibration(None, None)
    l_black = await _sample_median_5(LEFT_COLOR)
    r_black = await _sample_median_5(RIGHT_COLOR)

    l_cal = build_sensor_cal(l_white, l_black) if (l_white >= 0 and l_black >= 0) else None
    r_cal = build_sensor_cal(r_white, r_black) if (r_white >= 0 and r_black >= 0) else None
    return await _commit_calibration(l_cal, r_cal)


# ==============================================================================
# 8. THREE-LAYER INTERCHANGEABLE DOCK DISPATCHER (Approach + DOCK_MAP + Scorer)
# ==============================================================================
# --- Layer 1: Per-Location Approaches (navigate to standardized dock pose) ---
async def approach_farm(heading):
    """Aligns robot squarely in front of the Farm Dock (center)."""
    record_fail("NOT_IMPL")
    return (True, heading)


async def approach_city(heading):
    """Aligns robot squarely in front of the City Dock (bottom-right)."""
    record_fail("NOT_IMPL")
    return (True, heading)


async def approach_mine(heading):
    """Aligns robot squarely in front of the Mine Dock (top-right)."""
    record_fail("NOT_IMPL")
    return (True, heading)


DOCK_APPROACHES = {
    "farm": approach_farm,
    "city": approach_city,
    "mine": approach_mine,
}


# --- Layer 2: Per-Model Scoring Sequences (location-agnostic + M15 bonus) ---
async def score_m13_keystone(heading, dock_location):
    """Deliver Keystone Species onto Restoration Platform & raise Young Trees (Rule 19)."""
    record_fail("NOT_IMPL")
    return ("M13", dock_location, "keystone")


async def score_m14_seeds(heading, dock_location):
    """Deposit collected seeds into Replantation Station touching the mat."""
    record_fail("NOT_IMPL")
    return ("M14", dock_location, "seeds")


async def score_m15_architecture(heading, dock_location):
    """
    Complete Biocentric Architecture + clear away (No Equipment Constraint).
    Prioritizes the Environmental Bonus matching dock_location:
    'mine' -> nesting_canopy, 'city' -> garden_skylight, 'farm' -> compost_hatch
    """
    record_fail("NOT_IMPL")
    bonus_target = M15_BONUS_BY_DOCK.get(dock_location)
    return ("M15", dock_location, bonus_target)


DOCK_SCORERS = {
    "M13": score_m13_keystone,
    "M14": score_m14_seeds,
    "M15": score_m15_architecture,
}


# --- Layer 3: Unified Dispatcher ---
async def run_dock(dock_location, heading, run_approach=True):
    """Runs the location approach (optional) and dispatches DOCK_MAP[dock_location]."""
    approach_fn = DOCK_APPROACHES.get(dock_location)
    mission_id = DOCK_MAP.get(dock_location)
    scorer_fn = DOCK_SCORERS.get(mission_id)

    if approach_fn is None or scorer_fn is None:
        record_fail("DOCK_CFG")
        return None

    if run_approach:
        ok, heading = await approach_fn(heading)
        if not ok:
            record_fail("DOCK_APP")
            return None

    return await scorer_fn(heading, dock_location)


# ==============================================================================
# 9. MISSION RUN SLOTS (Replace stubs with your calibrated BIOGLOW runs)
# ==============================================================================
async def run_1():
    """Run 1 Template — Demonstrates CW-positive global headings, diagonal square, and HOLD."""
    heading = await init_run("RUN_1", start_heading=0.0)

    await gyro_drive(10.0, heading, max_speed=SPRINT_SPEED, stop_action=motor.COAST)
    if await line_square(reset_gyro=True, line_heading_deg=BOTTOM_DIAG_LINE_HEADING_DEG):
        heading = BOTTOM_DIAG_LINE_HEADING_DEG# Global frame preserved (0° = North)

    heading = 90.0# Face East (CW-positive)
    await turn_to(heading)
    await gyro_drive(2.0, heading, max_speed=APPROACH_SPEED)
    await safe_attachment(ATTACHMENT_D, 360, speed=ATTACHMENT_SPEED)

    arm_reset = AttachmentTask(ATTACHMENT_D, -360, speed=ATTACHMENT_SPEED)
    await gyro_drive(-4.0, heading, max_speed=CRUISE_SPEED, bg_task=arm_reset)
    await arm_reset.finish()

    await finish_run(is_final_run=False, release_drive=True,
                    att_b_stop=motor.HOLD, att_d_stop=motor.HOLD)


async def run_2():
    await init_run("RUN_2", start_heading=0.0)
    record_fail("NOT_IMPL")# replace with mission code
    await finish_run(is_final_run=False)


async def run_3():
    await init_run("RUN_3", start_heading=0.0)
    record_fail("NOT_IMPL")# replace with mission code
    await finish_run(is_final_run=False)


async def run_4():
    await init_run("RUN_4", start_heading=0.0)
    record_fail("NOT_IMPL")# replace with mission code
    await finish_run(is_final_run=True)


# ------------------------------------------------------------------------------
# M02 + M08 MISSION (added; everything above and below is the unchanged library)
# START POSITION BY HAND, EVERY RUN: B arm (left) fully DOWN at seed height,
# D arm (right) UP in its parked spot. Arm moves below are relative degrees.
# ------------------------------------------------------------------------------
M02_HEADING = 45.0
M02_APPROACH_IN = 10.5
M02_PULL_IN = 2.0
M02_BACKOFF_IN = -4.0
M02_PAUSE_MS = 300
M02_LIFT_DEG = 120            # B: down -> lifted
M02_BACK_RAISE_DEG = 40    # B: extra raise while backing off
M02_BACK_RAISE_SPEED = 60
M08_HEADING = 45.0
M08_LEG1_IN = 14.0
M08_LEG2_IN = 7.0
M08_LEG3_IN = 1.5
M08_B_UP_DEG = 270            # B: the rest of the way up (130 + 40 + 180 = 350)
M08_B_UP_SPEED = 180
M08_D_DOWN_DEG = -300        # D: hook down, only before the last leg
M08_D_LIFT_DEG = 180        # D: lift the vine
M08_D_LIFT_SPEED = 325
RETURN_BACKOUT_IN = -2.0    # straight back from M08 (negative = reverse)
RETURN_HEADING = 45.0        # 45 deg right of the final M08 heading
RETURN_HOME_IN = -34.0        # reverse into the left home base


async def m02_exploding_seeds(heading):
    heading = M02_HEADING
    await turn_to(heading)
    print("[M] turn {:.0f}: yaw={:.1f}".format(heading, get_yaw()))
    await gyro_drive(M02_APPROACH_IN, heading, max_speed=APPROACH_SPEED)
    await gyro_drive(M02_PULL_IN, heading, max_speed=APPROACH_SPEED)
    print("[M] at M02: yaw={:.1f}".format(get_yaw()))
    await safe_attachment(ATTACHMENT_B, M02_LIFT_DEG)
    await runloop.sleep_ms(M02_PAUSE_MS)
    # decel_zone_deg = whole move: turns off the jam check for this slow raise (timeout stays on)
    back_raise = AttachmentTask(ATTACHMENT_B, M02_BACK_RAISE_DEG, speed=M02_BACK_RAISE_SPEED,
                                decel_zone_deg=M02_BACK_RAISE_DEG)
    await gyro_drive(M02_BACKOFF_IN, heading, max_speed=APPROACH_SPEED, bg_task=back_raise)
    await back_raise.finish()
    print("[M] backed off: yaw={:.1f}".format(get_yaw()))
    return heading


async def m08_tangled_vine(heading):
    heading = 0.0
    await turn_to(heading)
    print("[M] turn {:.0f}: yaw={:.1f}".format(heading, get_yaw()))
    b_up = AttachmentTask(ATTACHMENT_B, M08_B_UP_DEG, speed=M08_B_UP_SPEED)
    await safe_attachment(ATTACHMENT_D, M08_D_DOWN_DEG)
    await gyro_drive(M08_LEG1_IN, heading, max_speed=APPROACH_SPEED, bg_task=b_up)
    await b_up.finish()
    print("[M] leg 1 done: yaw={:.1f}".format(get_yaw()))

    heading = M08_HEADING
    await turn_to(heading)
    print("[M] turn {:.0f}: yaw={:.1f}".format(heading, get_yaw()))
    await gyro_drive(M08_LEG2_IN, heading, max_speed=APPROACH_SPEED)
    print("[M] leg 2 done: yaw={:.1f}".format(get_yaw()))

    heading = 0.0
    await turn_to(heading)
    print("[M] turn {:.0f}: yaw={:.1f}".format(heading, get_yaw()))
    await runloop.sleep_ms(150)
    await gyro_drive(M08_LEG3_IN, heading, max_speed=APPROACH_SPEED)
    print("[M] leg 3 done: yaw={:.1f}".format(get_yaw()))
    await safe_attachment(ATTACHMENT_D, M08_D_LIFT_DEG, speed=M08_D_LIFT_SPEED)
    return heading


async def return_to_left_base(heading):
    await gyro_drive(RETURN_BACKOUT_IN, heading, max_speed=APPROACH_SPEED)
    print("[M] backed out of M08: yaw={:.1f}".format(get_yaw()))

    heading = RETURN_HEADING
    await turn_to(heading)
    print("[M] turn {:.0f}: yaw={:.1f}".format(heading, get_yaw()))
    await gyro_drive(RETURN_HOME_IN, heading, max_speed=CRUISE_SPEED)
    print("[M] home: yaw={:.1f}".format(get_yaw()))
    return heading


async def run_m02_m08():
    heading = await init_run("M02_M08", start_heading=0.0)
    heading = await m02_exploding_seeds(heading)
    heading = await m08_tangled_vine(heading)
    await return_to_left_base(heading)
    await finish_run(is_final_run=False, release_drive=True)


# ==============================================================================
# 10. PERSISTENT RUN SELECTOR (LEFT = Cycle, RIGHT = Launch, CENTER = E-Stop)
# ==============================================================================
RUNS = [
    ("M", run_m02_m08),
    ("0", run_0_calibrate),
    ("1", run_1),
    ("2", run_2),
    ("3", run_3),
    ("4", run_4),
]


async def main():
    motor_pair.pair(motor_pair.PAIR_1, LEFT_MOTOR, RIGHT_MOTOR)
    motion_sensor.set_yaw_face(motion_sensor.TOP)

    idx = INITIAL_RUN_INDEX % len(RUNS)
    light.color(light.POWER, color.BLUE)
    light_matrix.write(RUNS[idx][0])
    print("BIOGLOW BASE LIBRARY READY ({}). LEFT=Next, RIGHT=Launch.".format(VERSION))
    if not CONSTANTS_VERIFIED:
        print("[WARN] CONSTANTS_VERIFIED is False: measure placeholder constants before a match.")

    while True:
        if button.pressed(button.LEFT):
            await wait_button_release()
            idx = (idx + 1) % len(RUNS)
            light.color(light.POWER, color.BLUE)
            light_matrix.write(RUNS[idx][0])
            await sound.beep(520 + idx * 70, 50)

        elif button.pressed(button.RIGHT):
            await wait_button_release()
            label, fn = RUNS[idx]
            light_matrix.write("-")
            try:
                await fn()
            except Exception as e:# keep the program (and calibration) alive
                motor_pair.stop(motor_pair.PAIR_1, stop=motor.COAST)
                motor.stop(ATTACHMENT_B, stop=motor.HOLD)
                motor.stop(ATTACHMENT_D, stop=motor.HOLD)
                record_fail("EXC")
                print("[EXCEPTION]", RUN_STATE["name"], repr(e))
                await show_run_result()

            if idx == 0 and CAL["calibrated"]:
                idx = 1

            light.color(light.POWER, color.BLUE)
            light_matrix.write(RUNS[idx][0])

        await runloop.sleep_ms(20)


runloop.run(main())
