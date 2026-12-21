# ==============================================================================
# FLL 2026-2027 BIOGLOW™ — SPIKE PRIME (v3.6.1) MISSION 13 STANDALONE PROGRAM
# (Base library trimmed to M13: select 0 = calibrate, 1 = Run 2 M13, 2 = Run 5 M13)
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
FINE_SQUARE_TIMEOUT_MS = 3000# Pass 2 time cap
EDGE_KP = 1.5                # Pass 2 proportional gain (deg/s per reflection point; clamped)
EDGE_LOCK_BAND_FRACTION = 0.12 # Pass 2 lock band = this x (white - black) around edge_mid
EDGE_LOCK_MS = 40            # Pass 2: both sensors must hold in-band this long
SQUARE_SETTLE_MS = 200        # Let the chassis stop rocking before the end-of-square gyro zero

ATTACHMENT_SPEED = 650        # Standard motorized attachment speed

# --- Block-Code Conversion Constants (M13 Keystone Species) ---
BLOCK_PCT_TO_DPS = 11.1        # SPIKE block speed 100% ~ 1110 deg/s (medium motor max)
M13_D_FAST_SPEED = 1000        # Run 5 block "Motor D speed 100%" release stroke; tune down if D stalls
M13_D_STROKE_DEG = 360        # Both M13 blocks move Motor D exactly 1 rotation per stroke
M13_ATT_TIMEOUT_MS = 1500    # Per-stroke attachment watchdog
M13_LINE_SPRINT_IN = 32.0    # Run 2: sprint toward the bottom diagonal (line is 35-36 in out)
M13_LINE_SEARCH_IN = 8.0    # Run 2: max travel while line_square hunts for the line
M13_POST_LINE_IN = -0.5        # Run 2: move after squaring (negative = BACK UP); forward 3 put the drop 3 in too far left
M13_DOCK_TURN_DEG = -63.0    # Run 2: turn after squaring (negative = left / CCW)
M13_PUSH_IN = 2.0            # Run 2: final precision push into M13 (3.9 in jammed against the model)
M13_SQUARE_TWO_PASS = False    # Run 2: Pass 2 failed on the robot twice (see git log); Pass 1 only until redesigned
M13_DEBUG = True            # Print [M13] diagnostics to the Console (set False for matches)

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
DEFAULT_LEFT_BLACK = 26# Measured (Test 2, port E)
DEFAULT_RIGHT_WHITE = 90
DEFAULT_RIGHT_BLACK = 27# Measured (Test 2, port F)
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


def pct_to_dps(pct):
   """Converts a SPIKE block speed percentage into deg/s (BLOCK_PCT_TO_DPS per 1%)."""
   return int(abs(pct) * BLOCK_PCT_TO_DPS)


def block_steer_delta_deg(steering, rotations):
   """
   CW-positive heading change produced by a word-block "steer S for R rotations" move.
   Assumes the standard SPIKE steering mix (inner wheel = outer * (1 - |S|/50), so
   S=50 stops the inner wheel and S=100 pivots) and that R counts the outer wheel.
   Right steering (S > 0) returns a positive (CW) delta; left returns negative.
   """
   s = clamp(steering, -100, 100)
   outer_in = abs(rotations) * WHEEL_CIRCUMFERENCE_IN
   inner_in = outer_in * (1.0 - abs(s) / 50.0)
   delta = ((outer_in - inner_in) / TRACK_WIDTH_IN) * (180.0 / PI)
   return delta if s >= 0 else -delta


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
