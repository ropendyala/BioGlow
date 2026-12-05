# BIOGLOW Home-Mat Baseline Test Guide & Data Sheet

Nov 29, 2026 · @Sashi

## 1. Purpose and what to send back

This test measures our robot's baseline on the home mat, so we can set trustworthy starting values in the competition code. It takes about 25 minutes, runs from the hub buttons, and needs no coding.

When you finish, send back three things:

1. The completed data sheet (Section 9).
2. The full text of the SPIKE Console output, copied after each test.
3. A short note on which attachments were mounted on the robot during the test.

You do not need to change any numbers or fix anything the tests report. Record exactly what you see, including anything that fails.

## 2. Before you start

Tick each item, then confirm the wiring table matches the robot exactly.

- [ ] Robot is in its normal competition drive configuration, with the usual attachments mounted (write down which on the data sheet).
- [ ] Hub battery is at least 80%. A low battery changes motor behavior.
- [ ] Laptop or tablet is running SPIKE App 3.6.1 and is connected to the hub by USB or Bluetooth. The Console output is only visible while connected.
- [ ] Both drive tires are wiped clean with a slightly damp cloth or lint roller.
- [ ] The BIOGLOW mat is laid flat on the practice table under normal room lighting.
- [ ] You have a tape measure (inches), painter's tape, and a straight edge or long LEGO Technic beam.
- [ ] Both color sensors sit about 16 mm (about 2 LEGO modules) above the mat.

| Hub port | Component | Role |
| --- | --- | --- |
| A | Medium motor | Left drive wheel |
| C | Medium motor | Right drive wheel |
| B | Motor | Attachment B |
| D | Motor | Attachment D |
| E | Color sensor | Left downward sensor |
| F | Color sensor | Right downward sensor |

## 3. Load the script and learn the controls

The whole test runs from one script that you paste into SPIKE App once.

1. Open SPIKE App 3.6.1 and create a New Project, then choose Python.
2. Delete the default code.
3. Paste the complete script from Section 11, or open the attached file `bioglow_baseline_test.py` and paste its contents.
4. Open the Console panel at the bottom of the editor.
5. Click the yellow Play button. The hub shows `1` and the Console prints `HOME-MAT BASELINE TEST baseline_v2.0 READY.`

Hub buttons:

| Button | What it does |
| --- | --- |
| LEFT | Cycles through the tests: 1, 2, 3, 4, 5, then back to 1 |
| RIGHT | Runs the test shown on the hub. Pull your hand away straight after releasing it; the script waits 150 ms so your fingers do not bump the gyro |
| CENTER | Never press it. It stops the program immediately. To stop on purpose, use the Stop button in the app |

Each test beeps when it finishes. If a test prints `ABORT`, `ERROR` or `SIGN ERROR`, copy that text onto the data sheet and move on.

## 4. Test 1: Direction checks and crawl speeds

This test confirms the wheel and turn directions the competition code assumes, and whether the robot reaches the slow speeds the code relies on. Only record what you see; do not change anything.

Setup: put the robot on open mat with 14 in clear ahead and room to pivot in place.

1. Check the hub shows `1`, then press RIGHT and pull your hand away.
2. Watch the first two nudges. The left wheel (Port A) nudges, then the right wheel (Port C). Each must roll the robot forward. Note any wheel that rolls backward.
3. The robot then drives forward in three slow steps, about 9 in in total.
4. The robot pivots in place for about 1 second. It must turn left (counter-clockwise, seen from above).
5. A final slow pivot runs, then the robot beeps.
6. Copy every line the Console prints into the data sheet, especially each `PASS`, `CHECK` or `FAIL`.

What the lines should say:

| Check | Expected result |
| --- | --- |
| 1A: wheel nudges | Both wheels roll forward. Encoder moved: negative for the left wheel, positive for the right |
| 1B: straight crawl at 45, 130 and 140 deg/s | Each line shows 85% or more and `PASS` |
| 1C: pivot direction | Robot turned left, yaw is positive (above 10), `PASS` |
| 1D: pivot crawl at 45 deg/s | 85% or more and `PASS` |

A `CHECK` or `FAIL` is useful information, not a mistake. Record it and continue.

## 5. Test 2: Color sensor baseline

This test records the white and black reflection values each color sensor sees on our mat under home lighting. The robot does not move; you place it by hand and press RIGHT twice.

Use the white-bordered black navigation line on the bottom-center diagonal, or the horizontal leg of the top-left L-line. Both sensors must be able to sit over the white border together, and then over the black core together.

1. Press LEFT until the hub shows `2`, then press RIGHT. The hub shows `W`.
2. Place the robot so both sensors sit over the white border. The Console prints live readings for E and F, so you can see them settle.
3. Take your hands off the robot, then press RIGHT. The hub shows `B`.
4. Slide the robot so both sensors sit over the black core. Keep the same sensor height. Take your hands off, then press RIGHT.
5. The Console prints a dictionary for each sensor and a `STATUS` line. The `gap` must be 30 or more on both sensors.
6. Run the whole test a second time, picking the robot up and placing it again. Record both attempts.

Press LEFT at any prompt to cancel and start over.

The two attempts should agree within about 3 points for each white and black value. If they do not, run a third attempt and record all three in the notes.

## 6. Test 3: True wheel circumference

This test drives exactly 5.00 wheel rotations so you can measure how far the robot really travels. That gives the true wheel circumference, including tire compression from the robot's weight.

1. Clear a straight runway with at least 40 in of open mat ahead of the robot.
2. Stick a strip of painter's tape on the mat flush against the robot's rear bumper to mark the start line.
3. Press LEFT until the hub shows `3`, then press RIGHT and pull your hand away.
4. The robot drives straight for 1800 degrees (5.00 wheel rotations) and stops.
5. Measure the straight-line distance from the tape mark to the same point on the rear bumper, to the nearest 1/16 in.
6. Divide your measurement by the `Actual Wheel Rotations` the Console printed (about 5.0000). The result is the wheel circumference in inches. For example, 34.25 in divided by 5.0000 is 6.85 in.
7. Run Test 3 a second time and record both trials. The two measured distances should agree within 0.25 in. If they do not, run a third trial.
8. Before Test 4, press the Stop button in SPIKE App (never the hub's Center button). Near the top of the script, change `EST_WHEEL_CIRC_IN` (this robot: 10.875) to your averaged result. Then press Play again.

This step matters because Test 4 uses the wheel circumference to compute the robot's track width.

## 7. Test 4: Gyro drift, turning accuracy and track width

This test checks that the hub's gyro is steady, whether three full physical turns match what the gyro reports, and how wide the robot's wheel track is. Make sure you updated `EST_WHEEL_CIRC_IN` after Test 3 first.

1. Choose open mat where the robot can spin in place without touching any model or wall.
2. Lay a strip of painter's tape flat on the mat along the robot's right side, just outside the right wheel with a hair-width gap, extending a few inches past the front and rear. This is your visual reference.
3. Press LEFT until the hub shows `4`, then press RIGHT. Do not touch the table or the robot.
4. The robot sits still for 3 seconds to measure drift, then pivots three full turns counter-clockwise (left). This takes about 15 seconds.
5. In the Console, check the 3-second static drift. It should be under 0.5 degrees. If it is above 1.0 degree, power-cycle the hub and run Test 4 again.
6. Record `Reported Turn Angle` (it should be about +1080 and positive), `Avg Wheel Degrees` and `Effective TRACK_WIDTH_IN`.
7. Look at the robot against your tape line. Record whether it lined up flush, stopped short, or went over, and estimate by how many degrees.

If the robot turns clockwise, or the Console prints `SIGN ERROR`, stop and send the Console text unchanged. Do not try to fix it.

You only record Over or Short in degrees. We will compute the gyro correction from your numbers.

## 8. Test 5 (optional): Free-push monitor and line headings

Tests 1 to 4 give all the baseline constants. Test 5 is optional: it lets you roll the robot by hand while the Console prints live distance, heading, color readings and attachment angles every 0.3 seconds.

If you have time, use it to measure the heading of each navigation line:

1. Push the robot flush against the south (bottom) wall of the table, square to the wall.
2. Press LEFT until the hub shows `5`, then press RIGHT. The script zeroes the heading. Take your hands off until `Zeroed!` appears.
3. Roll the robot onto the bottom-center diagonal line until both sensors read the same value at the same edge of the line (the live `E` and `F` readings match).
4. Hold it still and read `Heading(right+)` in the Console. Write it on the data sheet.
5. Repeat on the horizontal leg of the top-left L-line, then the top-right L-line. Do not re-zero between lines; roll the robot back to the south wall and re-zero if you lose the position.
6. Press RIGHT again to exit.

`Heading(right+)` is positive when the robot has turned clockwise (to the right) from the wall.

## 9. Data capture sheet

Fill in every value you can. Type straight into the table cells, then send the finished doc back with the Console text.

| Field | Entry |
| --- | --- |
| Tester name |  |
| Date |  |
| Battery level at start (%) |  |
| Room lighting (bright, normal or dim) |  |
| Attachments mounted on the robot |  |
| Script version printed in Console (should be baseline\_v2.0) |  |

### Test 1: Direction checks and crawl speeds

| Measurement | Recorded value | Notes |
| --- | --- | --- |
| 1A: left wheel (Port A) rolled forward? Yes or No |  | If No, we flip the left sign |
| 1A: right wheel (Port C) rolled forward? Yes or No |  | If No, we flip the right sign |
| 1A: encoder moved, left / right (deg) |  | Expect negative / positive |
| 1B: crawl at 45 deg/s, achieved (deg/s) and % |  | PASS or CHECK |
| 1B: crawl at 130 deg/s, achieved (deg/s) and % |  | PASS or CHECK |
| 1B: crawl at 140 deg/s, achieved (deg/s) and % |  | PASS or CHECK |
| 1C: robot turned left? Yes or No |  |  |
| 1C: yaw after pivot (deg) |  | Expect positive, PASS or FAIL |
| 1D: pivot crawl at 45 deg/s, achieved (deg/s) and % |  | PASS or CHECK |

### Test 2: Color sensor baseline

| Measurement | Attempt 1 | Attempt 2 |
| --- | --- | --- |
| Left sensor (Port E): white |  |  |
| Left sensor (Port E): black |  |  |
| Left sensor (Port E): gap |  |  |
| Right sensor (Port F): white |  |  |
| Right sensor (Port F): black |  |  |
| Right sensor (Port F): gap |  |  |
| STATUS line (PASS or FAIL) |  |  |
| Line used (diagonal or top-left L-line) |  |  |

### Test 3: Wheel circumference

| Measurement | Trial 1 | Trial 2 |
| --- | --- | --- |
| Measured distance (in) | 54.375 (5 rotations) |  |
| Actual Wheel Rotations (from Console) |  |  |
| Final Yaw Error (deg) |  |  |

Calculated wheel circumference, averaged (in), from measured distance divided by rotations: 10.875 in

### Test 4: Gyro, turning and track width

| Measurement | Recorded value | Notes |
| --- | --- | --- |
| 3-second static drift (deg) | 0.0 (0.0 deg/sec) | Goal: under 0.5 |
| Reported Turn Angle (deg) | +1080.5 | Expect about +1080 |
| Robot turned counter-clockwise? Yes or No | Yes |  |
| Avg Wheel Degrees | 1405.0 |  |
| Effective TRACK\_WIDTH\_IN (in) | 4.503 (recomputed with 10.875; 4.489 as printed) | Uses the updated circumference. Corrected for the 10 deg overshoot: 4.46 |
| Return alignment after 3 turns: flush, short by \_\_\_ deg or over by \_\_\_ deg | Over by 10 deg | Visual check against tape |

### Test 5 (optional): Line headings

| Line | Heading(right+) in degrees |
| --- | --- |
| Bottom-center diagonal |  |
| Top-left L-line, horizontal leg |  |
| Top-right L-line, horizontal leg |  |

### Raw Console output

Paste the full Console text for each test below, with the test number above each paste.

```text
[Paste SPIKE App Console output here]
```

## 10. Troubleshooting

In every case below, copy the Console text onto the data sheet before you retry.

| What you see | Likely cause | What to do |
| --- | --- | --- |
| `ABORT: the hub is not sitting still` | The robot or table was touched or bumped while the gyro zeroed | Let go, wait 3 seconds, press RIGHT again |
| Hub shows `-` for more than 5 seconds | Same as above | Let go of the robot and wait; if it stays, press Stop in the app and Play again |
| Test 2 says `FAIL` and `gap < 30` | Sensor height is off, or a sensor was not fully on white or fully on black | Check height is about 16 mm, check both sensors, run Test 2 again |
| `ERROR: a color sensor returned no valid reading` | A color sensor cable is loose, or it is in the wrong port | Check Ports E and F, run Test 2 again |
| `SIGN ERROR`, or robot turns clockwise in Test 1C or Test 4 | Direction assumption does not match the robot | Do not edit the script. Send the Console text |
| A wheel rolls backward in Test 1A | Motor direction differs from the assumption | Record it and carry on. We will correct the sign |
| Test 1 shows `CHECK` on a crawl speed | Robot is not reaching the commanded slow speed | Check battery and wipe the tires, run Test 1 once more, record both results |
| `TEST ERROR: ...` | Script hit an unexpected problem | Send the exact text |
| Program stops unexpectedly | CENTER was pressed | Press Play to restart; no data is lost on the sheet |
| Console is empty | Hub is not connected to the app | Reconnect by USB or Bluetooth and press Play again |

## 11. Appendix: test script (baseline\_v2.0)

Copy everything in the block below into a new SPIKE App 3.6.1 Python project. The only line you edit is `EST_WHEEL_CIRC_IN`, once, after Test 3.

```python
from hub import port, motion_sensor, light_matrix, button, sound
import color_sensor
import motor
import motor_pair
import runloop
import time

# ==========================================================================
# BIOGLOW HOME-MAT BASELINE TEST SCRIPT  (v2.0)
# SPIKE App 3.6.1 - Python.  Paste into a NEW Python project and press Play.
#   LEFT button  = next test (1 -> 2 -> 3 -> 4 -> 5 -> 1 ...)
#   RIGHT button = run the test shown on the hub
#   NEVER press the CENTER button (it stops the program).
# ==========================================================================

SCRIPT_VERSION = "baseline_v2.0"

# --- Hardware ports (must match the wiring table in the guide) ---
LEFT_MOTOR = port.A
RIGHT_MOTOR = port.C
ATTACHMENT_B = port.B
ATTACHMENT_D = port.D
LEFT_COLOR = port.E
RIGHT_COLOR = port.F

# --- Individual-wheel forward signs (Test 1 confirms these) ---
LEFT_FWD = -1
RIGHT_FWD = 1

# --- Starting wheel estimate. After Test 3, stop the program, replace this
#     number with your measured WHEEL_CIRCUMFERENCE_IN, then press Play again. ---
EST_WHEEL_CIRC_IN = 10.875

# --- Number of full turns in Test 4 (3 turns makes the visual check 3x more precise) ---
TURNS = 3


# ==========================================================================
# HELPERS
# Yaw sign in this script: COUNTER-CLOCKWISE (left) = POSITIVE (native SPIKE).
# ==========================================================================
def get_yaw():
    return motion_sensor.tilt_angles()[0] / 10.0


def angle_error(target, current):
    return ((target - current + 180.0) % 360.0) - 180.0


def reset_encoders():
    motor.reset_relative_position(LEFT_MOTOR, 0)
    motor.reset_relative_position(RIGHT_MOTOR, 0)


def avg_wheel_deg():
    return (abs(motor.relative_position(LEFT_MOTOR)) +
            abs(motor.relative_position(RIGHT_MOTOR))) / 2.0


def safe_pos(m_port):
    try:
        return motor.relative_position(m_port)
    except Exception:
        return None


def safe_ref(c_port):
    try:
        return color_sensor.reflection(c_port)
    except Exception:
        return -1


async def wait_release():
    """Waits until both buttons are released so your hand never bumps the robot."""
    while button.pressed(button.LEFT) or button.pressed(button.RIGHT):
        await runloop.sleep_ms(10)
    await runloop.sleep_ms(150)


async def zero_gyro_at_rest():
    """Zeroes yaw only while the hub is still. Returns False if the hub never settles."""
    motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)
    motion_sensor.set_yaw_face(motion_sensor.TOP)
    await runloop.until(motion_sensor.stable, timeout=3000)
    if not motion_sensor.stable():
        print("ABORT: the hub is not sitting still. Let go of the robot and run the test again.")
        await sound.beep(220, 400)
        return False
    await runloop.sleep_ms(60)
    motion_sensor.reset_yaw(0)
    t0 = time.ticks_ms()
    while abs(get_yaw()) > 0.5 and time.ticks_diff(time.ticks_ms(), t0) < 250:
        await runloop.sleep_ms(5)
    await runloop.sleep_ms(40)
    return True


# ==========================================================================
# TEST 1: DIRECTION CHECKS & CRAWL SPEEDS
# ==========================================================================
async def test_1_direction_and_crawl():
    print("\n=== TEST 1: DIRECTION CHECKS & CRAWL SPEEDS ===")
    print("Keep 14 in of clear mat ahead of the robot. Watch the wheels.")
    await sound.beep(660, 100)

    # 1A. Each wheel alone (visual polarity check)
    for name, m_port, fwd in (("LEFT (Port A)", LEFT_MOTOR, LEFT_FWD),
                              ("RIGHT (Port C)", RIGHT_MOTOR, RIGHT_FWD)):
        print("1A:", name, "nudges - it must roll the robot FORWARD...")
        motor.reset_relative_position(m_port, 0)
        motor.run(m_port, 160 * fwd)
        await runloop.sleep_ms(300)
        motor.stop(m_port, stop=motor.HOLD)
        await runloop.sleep_ms(500)
        print("    encoder moved", motor.relative_position(m_port),
              "deg (expected sign:", "negative" if fwd < 0 else "positive", ")")
        motor.stop(m_port, stop=motor.COAST)

    # 1B. Straight crawl: does the robot actually reach the commanded speed?
    print("1B: straight crawl - robot drives FORWARD about 9 in in total...")
    for vel in (45, 130, 140):
        reset_encoders()
        motor_pair.move(motor_pair.PAIR_1, 0, velocity=vel)
        await runloop.sleep_ms(500)
        t_a = time.ticks_ms()
        p0 = avg_wheel_deg()
        await runloop.sleep_ms(1000)
        t_b = time.ticks_ms()
        p1 = avg_wheel_deg()
        motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)
        secs = time.ticks_diff(t_b, t_a) / 1000.0
        achieved = (p1 - p0) / secs
        pct = 100.0 * achieved / vel
        status = "PASS" if pct >= 85 else "CHECK"
        print("    commanded", vel, "deg/s -> achieved", round(achieved, 1),
              "deg/s (", round(pct), "% )", status)
        await runloop.sleep_ms(300)

    # 1C. Pivot direction: steering -100 must turn LEFT (CCW) and yaw must go POSITIVE
    print("1C: pivot direction check (steering -100)...")
    if not await zero_gyro_at_rest():
        return
    motor_pair.move(motor_pair.PAIR_1, -100, velocity=90)
    await runloop.sleep_ms(1000)
    motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)
    await runloop.sleep_ms(300)
    yaw_after = get_yaw()
    print("    yaw after pivot =", round(yaw_after, 1), "deg")
    print("    The robot must have turned LEFT (counter-clockwise, seen from above)")
    print("    and yaw must be POSITIVE:", "PASS" if yaw_after > 10 else "FAIL - report this")

    # 1D. Pivot crawl at the minimum turn speed
    print("1D: pivot crawl at 45 deg/s...")
    reset_encoders()
    motor_pair.move(motor_pair.PAIR_1, -100, velocity=45)
    await runloop.sleep_ms(500)
    t_a = time.ticks_ms()
    p0 = avg_wheel_deg()
    await runloop.sleep_ms(1000)
    t_b = time.ticks_ms()
    p1 = avg_wheel_deg()
    motor_pair.stop(motor_pair.PAIR_1, stop=motor.COAST)
    secs = time.ticks_diff(t_b, t_a) / 1000.0
    achieved = (p1 - p0) / secs
    pct = 100.0 * achieved / 45
    status = "PASS" if pct >= 85 else "CHECK"
    print("    commanded 45 deg/s -> achieved", round(achieved, 1),
          "deg/s (", round(pct), "% )", status)
    print("=== TEST 1 COMPLETE. Record every PASS/CHECK line. ===")
    await sound.beep(880, 150)


# ==========================================================================
# TEST 2: COLOR SENSOR BASELINE (guided two-tap, same method as match-day Run 0)
# ==========================================================================
async def capture_median(c_port, samples=5, gap_ms=10):
    vals = []
    for _ in range(samples):
        r = safe_ref(c_port)
        if 0 <= r <= 100:
            vals.append(r)
        await runloop.sleep_ms(gap_ms)
    if not vals:
        return None
    vals.sort()
    return vals[len(vals) // 2]


async def wait_right_or_left():
    """Shows live E/F readings. RIGHT = continue (True), LEFT = cancel (False)."""
    last_print = time.ticks_ms()
    while True:
        if button.pressed(button.RIGHT):
            await wait_release()
            return True
        if button.pressed(button.LEFT):
            await wait_release()
            return False
        if time.ticks_diff(time.ticks_ms(), last_print) >= 400:
            print("    live  E:", safe_ref(LEFT_COLOR), " F:", safe_ref(RIGHT_COLOR))
            last_print = time.ticks_ms()
        await runloop.sleep_ms(20)


def sensor_summary(white, black):
    gap = white - black
    return {
        "white": white,
        "black": black,
        "gap": gap,
        "black_enter": int(black + gap * 0.25),
        "black_exit": int(black + gap * 0.50),
        "white_thresh": int(black + gap * 0.75),
        "edge_mid": int(black + gap * 0.50),
    }


async def test_2_color_calibration():
    print("\n=== TEST 2: COLOR SENSOR BASELINE (guided, 2 taps) ===")
    print("Both sensors should sit about 16 mm above the mat. LEFT button = cancel.")
    await sound.beep(660, 100)

    light_matrix.write("W")
    print("STEP W: put BOTH sensors over the WHITE border, then press RIGHT.")
    if not await wait_right_or_left():
        print("Cancelled.")
        return
    l_white = await capture_median(LEFT_COLOR)
    r_white = await capture_median(RIGHT_COLOR)
    await sound.beep(880, 80)

    light_matrix.write("B")
    print("STEP B: put BOTH sensors over the BLACK core, then press RIGHT.")
    if not await wait_right_or_left():
        print("Cancelled.")
        return
    l_black = await capture_median(LEFT_COLOR)
    r_black = await capture_median(RIGHT_COLOR)

    if None in (l_white, r_white, l_black, r_black):
        print("ERROR: a color sensor returned no valid reading. Check Ports E and F and re-run.")
        await sound.beep(220, 400)
        return

    l_cal = sensor_summary(l_white, l_black)
    r_cal = sensor_summary(r_white, r_black)
    print("LEFT  (Port E):", l_cal)
    print("RIGHT (Port F):", r_cal)
    if l_cal["gap"] >= 30 and r_cal["gap"] >= 30:
        print("STATUS: PASS (gap >= 30 on both sensors)")
        await sound.beep(880, 150)
    else:
        print("STATUS: FAIL - gap < 30. Check sensor height (about 16 mm), that BOTH")
        print("        sensors were fully on white, then fully on black, and re-run.")
        await sound.beep(220, 350)


# ==========================================================================
# TEST 3: TRUE WHEEL CIRCUMFERENCE (5.00 wheel rotations)
# ==========================================================================
async def test_3_wheel_circumference():
    print("\n=== TEST 3: WHEEL CIRCUMFERENCE (5.00 ROTATIONS) ===")
    print("Rear bumper on the tape mark. Keep 40 in of clear mat ahead.")
    await sound.beep(660, 100)
    if not await zero_gyro_at_rest():
        return

    target_deg = 1800.0
    max_speed = 300
    min_speed = 110
    ramp_deg = 140.0

    reset_encoders()
    t0 = time.ticks_ms()

    while True:
        traveled = avg_wheel_deg()
        if traveled >= target_deg or time.ticks_diff(time.ticks_ms(), t0) > 12000:
            break

        remaining = target_deg - traveled
        ramp_up = min_speed + (max_speed - min_speed) * (traveled / ramp_deg)
        ramp_down = min_speed + (max_speed - min_speed) * (remaining / ramp_deg)
        vel = int(min(max_speed, ramp_up, ramp_down))

        err = angle_error(0.0, get_yaw())
        corr = max(-40, min(40, int(-err * 1.6)))
        motor_pair.move(motor_pair.PAIR_1, corr, velocity=vel)
        await runloop.sleep_ms(5)

    motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)
    await runloop.sleep_ms(200)

    actual_rotations = avg_wheel_deg() / 360.0
    final_yaw = get_yaw()
    motor_pair.stop(motor_pair.PAIR_1, stop=motor.COAST)

    print("Actual Wheel Rotations:", round(actual_rotations, 4),
          "| Final Yaw Error:", round(final_yaw, 2), "deg")
    print("ACTION: measure start-to-finish distance (same point on the rear bumper).")
    print("FORMULA: WHEEL_CIRCUMFERENCE_IN = Measured_Inches /", round(actual_rotations, 4))
    print("         WHEEL_CIRCUMFERENCE_CM = Measured_CM /", round(actual_rotations, 4))
    await sound.beep(880, 150)


# ==========================================================================
# TEST 4: GYRO DRIFT, MULTI-TURN ACCURACY & TRACK WIDTH
# ==========================================================================
async def test_4_gyro_and_track_width():
    print("\n=== TEST 4: GYRO DRIFT,", TURNS, "x 360 TURN & TRACK WIDTH ===")
    await sound.beep(660, 100)
    if not await zero_gyro_at_rest():
        return

    # 4A. 3-second static drift
    print("Measuring 3-second static gyro drift (hands off)...")
    await runloop.sleep_ms(3000)
    drift_3s = get_yaw()
    print("3-Second Static Drift:", round(drift_3s, 2), "deg (",
          round(drift_3s / 3.0, 3), "deg/sec )")

    # 4B. Unwrapped counter-clockwise pivot
    target_total = 360.0 * TURNS
    print("Pivoting", TURNS, "full turns COUNTER-CLOCKWISE (left)...")
    if not await zero_gyro_at_rest():
        return
    reset_encoders()

    prev_yaw = get_yaw()
    total_yaw = 0.0
    settled = 0
    sign_error = False
    t0 = time.ticks_ms()

    while time.ticks_diff(time.ticks_ms(), t0) < 30000:
        curr_yaw = get_yaw()
        total_yaw += angle_error(curr_yaw, prev_yaw)
        prev_yaw = curr_yaw

        if time.ticks_diff(time.ticks_ms(), t0) > 2000 and total_yaw < -30.0:
            sign_error = True
            break

        rem = target_total - total_yaw
        if abs(rem) <= 0.6:
            settled += 1
            if settled >= 4:
                break
            motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)
        else:
            settled = 0
            vel = max(45, min(220, int(abs(rem) * 3.5)))
            steer = -100 if rem > 0 else 100
            motor_pair.move(motor_pair.PAIR_1, steer, velocity=vel)

        await runloop.sleep_ms(5)

    motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)
    await runloop.sleep_ms(150)

    if sign_error:
        motor_pair.stop(motor_pair.PAIR_1, stop=motor.COAST)
        print("SIGN ERROR: the robot turned the wrong way. Do not continue; report this.")
        await sound.beep(220, 500)
        return

    wheel_deg = avg_wheel_deg()
    est_track_in = (wheel_deg / (360.0 * TURNS)) * (EST_WHEEL_CIRC_IN / 3.14159)
    motor_pair.stop(motor_pair.PAIR_1, stop=motor.COAST)

    print("Reported Turn Angle:   ", round(total_yaw, 2), "deg (target", int(target_total), ")")
    print("Avg Wheel Degrees:     ", round(wheel_deg, 1), "deg")
    print("Effective TRACK_WIDTH_IN (using EST_WHEEL_CIRC_IN):", round(est_track_in, 3), "in")
    print("CHECK: the robot must have turned COUNTER-CLOCKWISE and Reported Turn Angle must be POSITIVE.")
    print("CHECK: compare the robot to your tape line, estimate degrees Short or Over.")
    print("       GYRO_SCALE = (", int(target_total), "+ Over - Short ) /", int(target_total))
    print("       Leave GYRO_SCALE at 1.00 if the error is under 3 degrees.")
    await sound.beep(880, 150)


# ==========================================================================
# TEST 5 (OPTIONAL): FREE-PUSH MAT TAPE MEASURE
# ==========================================================================
async def test_5_free_push_monitor():
    print("\n=== TEST 5: FREE-PUSH TAPE MEASURE (tap RIGHT to exit) ===")
    await sound.beep(660, 100)
    motor_pair.stop(motor_pair.PAIR_1, stop=motor.COAST)
    for p in (LEFT_MOTOR, RIGHT_MOTOR, ATTACHMENT_B, ATTACHMENT_D):
        try:
            motor.stop(p, stop=motor.COAST)
            motor.reset_relative_position(p, 0)
        except Exception:
            pass

    if not await zero_gyro_at_rest():
        return
    motor_pair.stop(motor_pair.PAIR_1, stop=motor.COAST)
    print("Zeroed! Roll the robot by hand to any landmark...")

    last_print = time.ticks_ms() - 300
    while not button.pressed(button.RIGHT):
        if time.ticks_diff(time.ticks_ms(), last_print) >= 300:
            l_deg = motor.relative_position(LEFT_MOTOR) * LEFT_FWD
            r_deg = motor.relative_position(RIGHT_MOTOR) * RIGHT_FWD
            dist_in = (((l_deg + r_deg) / 2.0) / 360.0) * EST_WHEEL_CIRC_IN
            yaw = get_yaw()
            print("Dist:", round(dist_in, 2), "in | Yaw(left+):", round(yaw, 1),
                  "| Heading(right+):", round(-yaw, 1) + 0.0,
                  "| E:", safe_ref(LEFT_COLOR), "F:", safe_ref(RIGHT_COLOR),
                  "| B:", safe_pos(ATTACHMENT_B), "D:", safe_pos(ATTACHMENT_D))
            last_print = time.ticks_ms()
        await runloop.sleep_ms(20)

    await wait_release()
    print("=== EXITED FREE-PUSH MONITOR ===")
    await sound.beep(520, 120)


# ==========================================================================
# MAIN SELECTOR (LEFT = NEXT TEST, RIGHT = RUN)
# ==========================================================================
TESTS = [
    test_1_direction_and_crawl,
    test_2_color_calibration,
    test_3_wheel_circumference,
    test_4_gyro_and_track_width,
    test_5_free_push_monitor,
]


async def main():
    motor_pair.pair(motor_pair.PAIR_1, LEFT_MOTOR, RIGHT_MOTOR)
    idx = 0
    light_matrix.write(str(idx + 1))
    print("HOME-MAT BASELINE TEST", SCRIPT_VERSION, "READY.")
    print("Press LEFT to choose a test (1-5), RIGHT to run it. Never press CENTER.")

    while True:
        if button.pressed(button.LEFT):
            await wait_release()
            idx = (idx + 1) % len(TESTS)
            light_matrix.write(str(idx + 1))
            await sound.beep(500 + idx * 80, 60)

        elif button.pressed(button.RIGHT):
            await wait_release()
            light_matrix.write("-")
            try:
                await TESTS[idx]()
            except Exception as e:
                motor_pair.stop(motor_pair.PAIR_1, stop=motor.COAST)
                print("TEST ERROR:", e)
                await sound.beep(220, 500)
            light_matrix.write(str(idx + 1))

        await runloop.sleep_ms(20)


runloop.run(main())
```
