from hub import port, motion_sensor, light_matrix, light, button, sound
import color
import motor
import motor_pair
import runloop
import time
VERSION = '2026-12-22_run1_v1.5_final'
# ---- hardware ---------------------------------------------------------------
LEFT_MOTOR = port.A
RIGHT_MOTOR = port.C
ARM_B = port.B          # left arm: M02 bar, then raised for M08
ARM_D = port.D          # right arm: M08 vine hook
WHEEL_CIRCUMFERENCE_IN = 10.875
GYRO_SCALE = 1.0093
# ---- driving ----------------------------------------------------------------
DRIVE_SPEED = 240
MIN_DRIVE_SPEED = 140
MAX_TURN_SPEED = 220
MIN_TURN_SPEED = 45
TURN_KP = 4.0
TURN_KD = 0.025
DRIVE_KP = 1.6
DRIVE_KD = 0.003
MAX_STEER = 45
ARM_SPEED = 650
# ---- arm positions, ABSOLUTE encoder degrees (0 = both arms parked at program start / LEFT button)
B_LOW = 0            # bar under the M02 seeds
M02_LIFT_DEG = 130    # lift from B_LOW
M02_BACK_RAISE_DEG = 40 # extra raise while backing out, in parallel with the drive (was 10)
M02_BACK_RAISE_SPEED = 60  # deg/s: 30 deg takes ~0.75 s, about as long as the 4 in back-off (~0.8 s)
B_LIFT = B_LOW + M02_LIFT_DEG                 # -215
B_BACK = B_LIFT + M02_BACK_RAISE_DEG          # -185
B_END = -5              # same end position as the old v0.7 run
D_LOW = -300            # vine hook down
D_END = -120            # D_LOW + 180 lift at the end
D_LIFT_SPEED = 325
# ---- M02 (tested numbers) ---------------------------------------------------
H_M02 = 45.0
M02_APPROACH_IN = 10.5
M02_PULL_IN = 2.0
M02_PAUSE_MS = 300
M02_BACKOFF_IN = -4.0
RUN_M08 = True         # True = M02 then M08. False = M02 only.
# ---- M08 (your original numbers) -------------------------------------------
H_NORTH = 0.0
H_M08 = 45.0
M08_LEG1_IN = 14.0
M08_LEG2_IN = 8.5
M08_LEG3_IN = 2.0

def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v

def angle_error(target, cur):
    return (target - cur + 180.0) % 360.0 - 180.0

def get_yaw():
    return angle_error(-(motion_sensor.tilt_angles()[0] * 0.1) * GYRO_SCALE, 0.0)

async def reset_yaw():
    motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)
    motion_sensor.set_yaw_face(motion_sensor.TOP)
    await runloop.until(motion_sensor.stable, timeout=1200)
    await runloop.sleep_ms(60)
    motion_sensor.reset_yaw(0)
    await runloop.sleep_ms(100)

async def turn_once(target, max_speed=MAX_TURN_SPEED, timeout_ms=3000):
    t0 = time.ticks_ms()
    prev_ms = t0
    prev_err = angle_error(target, get_yaw())
    in_tol = 0
    while time.ticks_diff(time.ticks_ms(), t0) < timeout_ms:
        now = time.ticks_ms()
        err = angle_error(target, get_yaw())
        if abs(err) <= 1.0:
            motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)
            in_tol += 1
            if in_tol >= 3:
                break
        else:
            in_tol = 0
            dt = max(1, time.ticks_diff(now, prev_ms))
            control = err * TURN_KP + ((err - prev_err) / (dt / 1000.0)) * TURN_KD
            if control * err <= 0:
                motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)
            else:
                vel = clamp(int(abs(control)), MIN_TURN_SPEED, max_speed)
                motor_pair.move(motor_pair.PAIR_1, 100 if err > 0 else -100, velocity=vel)
        prev_err = err
        prev_ms = now
        await runloop.sleep_ms(5)
    motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)
    await runloop.sleep_ms(80)

async def turn_to(target):
    await turn_once(target)
    if abs(angle_error(target, get_yaw())) > 1.5:      # one slow corrective pass
        await turn_once(target, max_speed=90)
    print('[R] turn tgt={:.1f} yaw={:.1f} err={:.1f}'.format(target, get_yaw(), angle_error(target, get_yaw())))

async def drive(dist_in, heading, label, ramp_up=90.0, ramp_down=130.0):
    # Straight drive held on a gyro heading. Negative distance = reverse.
    target = abs(dist_in) / WHEEL_CIRCUMFERENCE_IN * 360.0
    sign = 1 if dist_in >= 0 else -1
    timeout_ms = max(2000, int(target / (DRIVE_SPEED * 0.45) * 1000) + 1500)
    motor.reset_relative_position(LEFT_MOTOR, 0)
    motor.reset_relative_position(RIGHT_MOTOR, 0)
    t0 = time.ticks_ms()
    prev_ms = t0
    y0 = get_yaw()
    prev_err = angle_error(heading, y0)
    first = True
    done = 0.0
    while True:
        now = time.ticks_ms()
        done = (abs(motor.relative_position(LEFT_MOTOR)) + abs(motor.relative_position(RIGHT_MOTOR))) / 2.0
        if done >= target or time.ticks_diff(now, t0) >= timeout_ms:
            break
        vel = int(min(DRIVE_SPEED, MIN_DRIVE_SPEED + (DRIVE_SPEED - MIN_DRIVE_SPEED) * (done / ramp_up), MIN_DRIVE_SPEED + (DRIVE_SPEED - MIN_DRIVE_SPEED) * ((target - done) / ramp_down)))
        err = angle_error(heading, get_yaw())
        dt = max(1, time.ticks_diff(now, prev_ms))
        d_err = 0.0 if first else (err - prev_err) / (dt / 1000.0)
        first = False
        prev_err = err
        prev_ms = now
        corr = clamp(int((err * DRIVE_KP + d_err * DRIVE_KD) * sign), -MAX_STEER, MAX_STEER)
        motor_pair.move(motor_pair.PAIR_1, corr, velocity=vel * sign)
        await runloop.sleep_ms(5)
    motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)
    print('[R] drive {:<8} req={:.1f}in act={:.1f}in yaw {:.1f}->{:.1f} ms={}'.format(
        label, dist_in, done / 360.0 * WHEEL_CIRCUMFERENCE_IN * sign, y0, get_yaw(), time.ticks_diff(time.ticks_ms(), t0)))

def arm_go(m_port, goal, speed=ARM_SPEED):
    # Start moving an arm to an ABSOLUTE position (non-blocking). Same start position every run.
    delta = goal - motor.relative_position(m_port)
    if abs(delta) > 2:
        motor.run_for_degrees(m_port, int(delta), speed, stop=motor.HOLD)

async def arm_wait(m_port, goal, timeout_ms=2000, tol=6):
    t0 = time.ticks_ms()
    while abs(motor.relative_position(m_port) - goal) > tol and time.ticks_diff(time.ticks_ms(), t0) < timeout_ms:
        await runloop.sleep_ms(10)
    actual = motor.relative_position(m_port)
    print('[R] arm {} goal={} actual={} ms={}{}'.format(m_port, goal, actual, time.ticks_diff(time.ticks_ms(), t0), '' if abs(actual - goal) <= tol else '  <-- NOT REACHED'))

async def run_m02_m08():
    await reset_yaw()
    # ---- M02 ----
    await turn_to(H_M02)
    arm_go(ARM_B, B_LOW)
    await drive(M02_APPROACH_IN, H_M02, 'm02 appr')
    await arm_wait(ARM_B, B_LOW)
    await drive(M02_PULL_IN, H_M02, 'm02 pull')
    arm_go(ARM_B, B_LIFT)
    await arm_wait(ARM_B, B_LIFT)
    await runloop.sleep_ms(M02_PAUSE_MS)
    arm_go(ARM_B, B_BACK, speed=M02_BACK_RAISE_SPEED)
    await drive(M02_BACKOFF_IN, H_M02, 'm02 back')
    if not RUN_M08:
        arm_go(ARM_B, B_END)                  # park the bar again so the robot is safe to pick up
        await arm_wait(ARM_B, B_END)
        return
    # ---- M08 ----
    await turn_to(H_NORTH)
    arm_go(ARM_D, D_LOW)
    arm_go(ARM_B, B_END)
    await drive(M08_LEG1_IN, H_NORTH, 'm08 leg1')
    await arm_wait(ARM_D, D_LOW)
    await arm_wait(ARM_B, B_END)
    await turn_to(H_M08)
    await drive(M08_LEG2_IN, H_M08, 'm08 leg2')
    await turn_to(H_NORTH)
    await drive(M08_LEG3_IN, H_NORTH, 'm08 leg3')
    arm_go(ARM_D, D_END, speed=D_LIFT_SPEED)
    await arm_wait(ARM_D, D_END, timeout_ms=2500)

def zero_arms():
    motor.reset_relative_position(ARM_B, 0)
    motor.reset_relative_position(ARM_D, 0)
    print('[R] arms zeroed (both must be parked)')

async def wait_release():
    while button.pressed(button.LEFT) or button.pressed(button.RIGHT):
        await runloop.sleep_ms(10)
    await runloop.sleep_ms(150)

async def main():
    motor_pair.pair(motor_pair.PAIR_1, LEFT_MOTOR, RIGHT_MOTOR)
    motion_sensor.set_yaw_face(motion_sensor.TOP)
    zero_arms()
    light.color(light.POWER, color.BLUE)
    light_matrix.write('1')
    print('RUN 1 M02->M08 READY ({}). Park both arms. LEFT = re-zero arms, RIGHT = run.'.format(VERSION))
    while True:
        if button.pressed(button.LEFT):
            await wait_release()
            zero_arms()
            await sound.beep(660, 80)
        if button.pressed(button.RIGHT):
            await wait_release()
            light_matrix.write('-')
            t0 = time.ticks_ms()
            try:
                await run_m02_m08()
                light.color(light.POWER, color.GREEN)
                await sound.beep(880, 90)
                await sound.beep(1175, 110)
            except Exception as e:
                motor.stop(ARM_B, stop=motor.HOLD)
                motor.stop(ARM_D, stop=motor.HOLD)
                light.color(light.POWER, color.RED)
                print('[R] EXCEPTION', repr(e))
            motor_pair.stop(motor_pair.PAIR_1, stop=motor.COAST)
            print('[R] done yaw={:.1f} total_ms={}'.format(get_yaw(), time.ticks_diff(time.ticks_ms(), t0)))
            await runloop.sleep_ms(900)
            light.color(light.POWER, color.BLUE)
            light_matrix.write('1')
        await runloop.sleep_ms(20)
runloop.run(main())
