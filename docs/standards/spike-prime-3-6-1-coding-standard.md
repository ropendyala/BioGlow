# BIOGLOW™ SPIKE Prime 3.6.1 Coding Standard
**Platform:** LEGO® Education SPIKE™ Prime (App Version 3.6.1, Python)  
**Competition:** FIRST® LEGO® League Challenge 2026–2027 — BIOGLOW™ Founders Edition  
**Purpose:** Definitive software engineering standard for reliable **orientation**, **direction**, **distance**, and **position** under real-world tournament conditions (battery sag, venue lighting shifts, dusty surfaces, table variations, and mechanical resistance).

---

## 1. Hardware Baseline & Centralized Configuration

### 1.1 Fixed Port Allocation & Robot Specifications
All competition code targets a standardized robot configuration operating at the Rule 3 four-motor limit:

| Hub Port | Hardware | Constant Name | Operational Role & Notes |
| :--- | :--- | :--- | :--- |
| `port.A` | Medium Motor | `LEFT_MOTOR` | Left drivetrain (`LEFT_FWD = -1` for individual `motor.run()`) |
| `port.C` | Medium Motor | `RIGHT_MOTOR` | Right drivetrain (`RIGHT_FWD = 1` for individual `motor.run()`) |
| `port.B` | Attachment Motor | `ATTACHMENT_B` | Dedicated auxiliary mission actuator |
| `port.D` | Attachment Motor | `ATTACHMENT_D` | Dedicated auxiliary mission actuator |
| `port.E` | Color Sensor | `LEFT_COLOR` | Downward-facing line catch & squaring (optimal height $\approx 16\text{ mm}$) |
| `port.F` | Color Sensor | `RIGHT_COLOR` | Downward-facing line catch & squaring (optimal height $\approx 16\text{ mm}$) |

* **Drivetrain Wheels:** $17.5\text{ cm}$ ($6.89\text{ in}$) nominal circumference, empirically calibrated on the competition mat.
* **Unit Discipline:** Use **one** linear unit across the entire codebase (inches or centimeters—never mix units within mission files) and **degrees** for all angles and motor rotations.
* **Untethered Execution Rule:** Never import the SPIKE `app` module (`import app`) in match code. Competition code runs standalone on the hub without a tethered computer.

### 1.2 Single Constants Block
Every tunable parameter must reside in one centralized configuration block at the top of the program. Mission code must never hardcode magic numbers inside motion or sensor calls:
* **Chassis Geometry:** `WHEEL_CIRCUMFERENCE_IN`, `TRACK_WIDTH_IN`
* **Launch & Navigation Line Orientation Constants (CW-Positive):**
  * `MAT_OFFSET_DEG`: Measured clockwise heading skew of the robot from true mat North when seated in the launch jig (positive $=$ robot starts aimed CW/right of North).
  * Per-segment navigation line constants: `HORIZ_LINE_NORTH_DEG` ($0.0^\circ$), `HORIZ_LINE_SOUTH_DEG` ($180.0^\circ$), `TOP_LEFT_DIAG_HEADING_DEG`, `TOP_RIGHT_DIAG_HEADING_DEG`, and `BOTTOM_DIAG_LINE_HEADING_DEG`.
* **Time-Scaled PD Control Gains (Derivative in $\text{deg/s}$):**
  * `DRIVE_KP` (start $\approx 1.6$), `DRIVE_KD` (start $0.003\text{ s}$; tune upward in $0.001\text{--}0.005\text{ s}$ range), `MAX_STEER` ($45$)
  * `TURN_KP` (start $\approx 4.0$), `TURN_KD` (start $0.025\text{ s}$; tune upward in $0.020\text{--}0.040\text{ s}$ range)
* **Speed Profiles ($\text{deg/s}$):** `SPRINT_SPEED`, `CRUISE_SPEED`, `APPROACH_SPEED`, `GENTLE_SPEED`, `MIN_DRIVE_SPEED`, `BREAKAWAY_DRIVE_SPEED`, `SQUARE_SPEED`, `FINE_SQUARE_SPEED`, `MAX_TURN_SPEED`, `MIN_TURN_SPEED`, `ATTACHMENT_SPEED`
* **Per-Sensor Calibration Defaults:** Independent startup references for each physical sensor—`DEFAULT_LEFT_WHITE`, `DEFAULT_LEFT_BLACK`, `DEFAULT_RIGHT_WHITE`, `DEFAULT_RIGHT_BLACK`—plus `MIN_CONTRAST_GAP` ($30$).

**Where Each Constant Comes From:** Every value in this section marked "measure" is a placeholder until it is measured on the physical robot and mat using the **Home-Mat Baseline Test Guide & Data Sheet** (`docs/testing/home-mat-baseline-test-guide.md`): Test 2 gives the per-sensor `DEFAULT_*` reflection values, Test 3 gives `WHEEL_CIRCUMFERENCE_IN`, Test 4 gives `TRACK_WIDTH_IN` and gyro scale, and optional Test 5 gives the navigation-line heading constants. `MAT_OFFSET_DEG` is measured by seating the robot in the launch jig and reading its heading against a known mat line. Do not run a competition match with any placeholder (e.g., `MAT_OFFSET_DEG = 0.0`, unmeasured diagonal headings) still in the constants block.

### 1.3 Change Control & Versioning
1. **Modify one constant at a time** and validate across at least $3$ consecutive runs before keeping the change. (This is the quick tuning check; the stricter $5$ cold-launch proof in §7.2 applies to final mission sign-off.)
2. **Maintain dated known-good backups** (e.g., `bioglow_2026_11_29_stable.llsp3`) after every clean full-table rehearsal. Never edit your sole tournament-ready file without saving a backup copy first.

---

## 2. Program Architecture & Motor Ownership

### 2.1 One Persistent Program with a Hub-Button Run Selector
All pre-match calibration and mission routines live inside **one persistent Python program** controlled by a hub-button Run Selector:
* **Calibration Persistence:** Pre-match color thresholds calibrated during the Rule 10 setup window remain stored in RAM across every run of the match without re-downloading code.
* **SPIKE 3.6.1 Button Mapping:** In SPIKE App 3.6.1 firmware, pressing the **Center button immediately terminates the running Python program**. `hub.button` reads only `button.LEFT` and `button.RIGHT`.
  * **Left Button:** Cycle through runs (`0` $=$ Pre-Match Calibration, `1`–`N` $=$ Missions), updating the $5 \times 5$ Light Matrix.
  * **Right Button:** Launch the currently selected run after waiting for full button release plus a $120\text{ ms}$ settle delay so technician hands clear the chassis cleanly.
  * **Center Button:** Reserved strictly as the firmware emergency stop.
* **Center-Button Reboot Recovery & Rule 13 Compliance:** Because RAM clears on program stop, an accidental Center-button press reverts sensor thresholds to startup defaults and resets the selector to `INITIAL_RUN_INDEX`. Under **Rule 13**, technicians may not touch anything outside Home or cause anything to move outside Home except launching—making mid-match recalibration on field lines illegal. Rely on empirically measured per-sensor defaults in Section 1.2 so recovery requires **$0\text{ seconds}$ of recalibration** and roughly **$4\text{--}6\text{ seconds}$** total to reopen the slot and step to the next run.

### 2.2 Standard Run Lifecycle & Attachment Hold Policy
Every mission run follows three uniform stages:
1. **`init_run(run_name, start_heading=0.0, apply_mat_offset=True)`:** Resets `fail_count = 0`, locks drivetrain motors (`motor.HOLD`), verifies hub stillness, zeroes hardware yaw, and sets `RUN_STATE["yaw_origin_deg"] = wrap_angle(start_heading + MAT_OFFSET_DEG)` (when `apply_mat_offset=True`).
2. **Mission Body:** Executes closed-loop motion, landmark re-localization, and protected attachment primitives using absolute global headings.
3. **`finish_run(is_final_run=False, release_drive=True, att_b_stop=motor.HOLD, att_d_stop=motor.HOLD)`:**
   * **Drivetrain Release:** Standard runs returning completely inside Home (Rules 12–15) release drive wheels with `motor.COAST` for fast technician pickups. On the **final run only** (`is_final_run=True`), the Rule 15–16 exception allows stopping the robot in place with no intent to relaunch without losing a Precision Token (this is a rule exception available any time, but only the final run should use it because it forfeits returning home); hold drive brakes (`motor.HOLD`) while remaining clear of all No-Equipment-Constraint models.
   * **Per-Port Attachment Brake Policy:** Attachment motors default to **`motor.HOLD`** on return so raised or loaded mechanisms do not drop when power relaxes. Pass `att_b_stop=motor.COAST` or `att_d_stop=motor.COAST` explicitly only for unloaded or passive-rest ports that technicians need free to reset by hand.
   * **Matrix Output:** Displays the run's control-loop execution status on the Light Matrix.

### 2.3 Single Motor Owner & Concurrency Rules (SPIKE 3.6.1)
Every motor port must have **exactly one owner** at any instant. Two tasks or APIs must never command the same motor simultaneously.
* **`runloop.run()` Scope:** In SPIKE App 3.6.1, `runloop.run(...)` starts the event loop once at module top level and cannot be called inside an `async def` routine.
* **`motor_pair` to Individual Motor Handoff Protocol:** Routines requiring independent wheel control (`line_square`, `wall_square`) must execute an explicit ownership handoff:
  1. Call `motor_pair.stop(motor_pair.PAIR_1, stop=motor.HOLD)` before issuing individual `motor.run(LEFT_MOTOR, ...)` / `motor.run(RIGHT_MOTOR, ...)` commands.
  2. Call `motor.stop(LEFT_MOTOR, stop=motor.HOLD)` and `motor.stop(RIGHT_MOTOR, stop=motor.HOLD)` on every exit path (normal and timeout) before issuing the next `motor_pair.move(...)`.
  3. Never interleave `motor_pair` and individual `motor` commands in the same loop.
* **Parallel Drive + Attachment Execution (Zero Poll Overshoot):** To run an attachment (`port.B` or `port.D`) concurrently with drivetrain travel (`port.A` and `port.C`):
  * **Primary Pattern (Firmware-Terminated Motion + Python Watchdog):** Start the attachment with non-awaited `motor.run_for_degrees(m_port, degrees, speed, stop=stop_action)` so the hub's internal $1\text{ kHz}$ controller manages deceleration and exact target braking without Python poll overshoot, while `AttachmentTask.step()` monitors `relative_position()` and `time.ticks_ms()` to abort via `motor.stop()` on jam or timeout. **Mandatory Bench Check:** Verify non-awaited `motor.run_for_degrees()` dispatches eagerly on your exact hub firmware during initial bring-up (takes $10\text{ seconds}$).
  * **Continuous-Run Fallback:** If firmware behavior ever requires continuous `motor.run()`, step velocity down to $\le 150\text{ deg/s}$ inside the final $45^\circ$ of travel (cutting poll overshoot below $1^\circ$) or verify mechanically that the mission tolerates $\ge 7^\circ$ overshoot.
  * Always call `await arm.finish()` to join before any dependent step. Never run parallel arm swings near **M10 (Fragile Microhabitats)** or tight clearances.

### 2.4 Three-Layer Interchangeable Dock Architecture (M13–M15)
Because teams assign **M13 (Keystone Species)**, **M14 (Seeds of Renewal)**, and **M15 (Biocentric Architecture)** to the **Farm**, **City**, and **Mine** docks before each match—and M15's $10$-point Environmental Bonus depends on dock location—separate dock logic into three clean layers:
1. **Per-Location Approach (`DOCK_APPROACHES`):** `approach_farm(heading)`, `approach_city(heading)`, and `approach_mine(heading)` navigate the robot from its run anchor to a standardized docking pose in front of that dock.
2. **Per-Model Scoring (`DOCK_SCORERS`):** `score_m13_keystone(heading, dock_location)`, `score_m14_seeds(heading, dock_location)`, and `score_m15_architecture(heading, dock_location)` perform the model-specific actions. `score_m15_architecture()` reads `dock_location` to prioritize that dock's Environmental Bonus (`mine` $=$ nesting canopy, `city` $=$ garden skylight, `farm` $=$ compost hatch).
3. **Central Dispatch (`DOCK_MAP` + `run_dock()`):** Changing dock assignments before a match requires editing only `DOCK_MAP`.

---

## 3. Orientation & Global Heading Control

### 3.1 Single Locked Sign Convention: Clockwise-Positive (CW-Positive)
The entire codebase locks strictly to **Clockwise-Positive** global mat headings so code matches compass diagrams, Word Blocks, and the SPIKE App Dashboard:
* $0^\circ$ $=$ **North** (upfield toward the shared opposing-table wall)
* $+90^\circ$ $=$ **East** (turning **Right / Clockwise**; `turn_to(90.0)` pivots right $90^\circ$)
* $-90^\circ$ $=$ **West** (turning **Left / Counter-Clockwise**; `turn_to(-90.0)` pivots left $90^\circ$)
* $\pm 180^\circ$ $=$ **South** (toward the technician side)

Because SPIKE 3.6.1's `motion_sensor.tilt_angles()[0]` natively reports counter-clockwise positive decidegrees in $[-1799, +1800]$, `raw_cw_yaw()` negates it centrally and `get_yaw()` adds the single software origin `RUN_STATE["yaw_origin_deg"]`:

```python
def wrap_angle(deg):
    return ((deg + 180.0) % 360.0) - 180.0

def raw_cw_yaw():
    return -(motion_sensor.tilt_angles()[0] * 0.1) * GYRO_SCALE

def get_yaw():
    return wrap_angle(raw_cw_yaw() + RUN_STATE["yaw_origin_deg"])

def angle_error(target, current):
    return ((target - current + 180.0) % 360.0) - 180.0
```

**Mandatory 30-Second CW Sign Bench Check (Before First Closed-Loop Run):** *(Part of the one-time hardware bring-up in §7.1; also repeat after any hub, motor-cable or gyro-mounting change.)* Whenever wiring a new chassis or hub, execute `bench_check_cw_sign()` (pulses `motor_pair.move(PAIR_1, 100, velocity=120)` for $500\text{ ms}$) and confirm **both** that the robot visually pivots **clockwise** and that `raw_cw_yaw()` reads **positive** ($> +5^\circ$). An inverted motor pair or gyro sign turns PD control into runaway positive feedback.

### 3.2 Unified Heading Origin (`yaw_origin_deg` + `MAT_OFFSET_DEG`)
Use **one single offset mechanism** (`RUN_STATE["yaw_origin_deg"]`) across the entire program—never stack a separate heading-offset helper on top of `yaw_origin_deg`:
* `MAT_OFFSET_DEG` is defined as the robot's measured clockwise skew from true mat North when seated in the launch jig (e.g., `+2.5` if the robot starts pointed $2.5^\circ$ CW/right of North).
* `init_run(start_heading=0.0, apply_mat_offset=True)` sets `yaw_origin_deg = wrap_angle(start_heading + MAT_OFFSET_DEG)`. Subsequent commands to `0.0` (North) or `90.0` (East) automatically correct out the initial launch skew.
* When `line_square(..., reset_gyro=True, line_heading_deg=...)` succeeds on a printed mat line, it overwrites `yaw_origin_deg = wrap_angle(line_heading_deg)`, automatically replacing the launch offset with the exact mat frame.

### 3.3 Rest-Only Gyro Initialization & Zeroing
Zeroing the gyro while moving, rocking, or being touched bakes permanent drift into the run:
1. Set hub orientation once at boot via `motion_sensor.set_yaw_face(motion_sensor.TOP)` (or matching mounting face constant).
2. Halt drive motors with `motor.HOLD`.
3. Wait for complete stillness: `await runloop.until(motion_sensor.stable, timeout=1200)` plus a $60\text{ ms}$ mechanical settling delay.
4. Call `motion_sensor.reset_yaw(0)`.
5. Poll `raw_cw_yaw()` until $|\text{raw\_cw\_yaw}()| < 0.5^\circ$ (with a $250\text{ ms}$ timeout), wait $40\text{ ms}$, and assign `RUN_STATE["yaw_origin_deg"] = wrap_angle(heading_deg)`.

### 3.4 Time-Scaled PD Turn Controller
Every turn loop computes derivative damping in real milliseconds via `time.ticks_diff(now, prev_ms)`:
* **True-Time PD Output:** With $\Delta t_{\text{ms}} = \max(1,\; \text{ticks\_diff}(\text{now}, \text{prev\_ms}))$:
  $$\dot{e} = \frac{e_{\text{curr}} - e_{\text{prev}}}{\Delta t_{\text{ms}} / 1000.0}, \qquad u = K_p \cdot e + K_d \cdot \dot{e}$$
  Converting from a $5\text{ ms}$ tick-based gain to true seconds scales $K_d$ by $\Delta t_{\text{s}} \approx 0.005$: start at **`TURN_KP = 4.0`**, **`TURN_KD = 0.025`** (range $0.020\text{--}0.040\text{ s}$) and tune upward on the physical mat.
* **CW-Positive Steering:** $e > 0$ commands `steering = +100` (CW/right); $e < 0$ commands `steering = -100` (CCW/left). If $u \cdot e \le 0$ (derivative braking exceeds proportional pull), hold brake cleanly instead of oscillating.
* **Minimum Output Floor:** Clamp speed to `[MIN_TURN_SPEED, MAX_TURN_SPEED]` ($45\text{--}220\text{ deg/s}$) so friction never stalls the turn short of target.
* **Time + Sample Settling:** Exit `turn_to()` only once $|e| \le \text{tolerance}$ ($1.0^\circ$) holds continuously for **both $\ge 15\text{ ms}$ (via `time.ticks_diff`) AND $\ge 2$ samples**.

---

## 4. Direction, Distance & Speed Management

### 4.1 Velocity Control, Speed Headroom & API Precision
* **Command Velocity ($\text{deg/s}$), Never Raw Power (`%`):** Closed-loop velocity commands let the hub compensate automatically for battery voltage sag and mat seam resistance.
* **Maintain $20\%\text{--}30\%$ Speed Headroom:** SPIKE 3.6.1 maximum input velocities are $\pm 1110\text{ deg/s}$ (Medium), $\pm 1050\text{ deg/s}$ (Large), and $\pm 660\text{ deg/s}$ (Small), while loaded chassis speeds drop with battery charge. Cap medium-motor sprints at **$550\text{--}650\text{ deg/s}$** so PD steering retains torque headroom.
* **Velocity Readback Quirk:** `motor.velocity(port)` returns a **percentage ($-100$ to $+100$)** rather than $\text{deg/s}$. Base all distance and stall calculations on `motor.relative_position(port)` deltas and `time.ticks_diff()`.

### 4.2 Averaged Encoders & Dual Empirical Wheel Calibration Formulas
* **Averaged Centerline Travel:** Always average both drive wheel encoders so steering adjustments do not skew distance:
  $$d_{\text{deg}} = \frac{|\text{pos}_{\text{left}}| + |\text{pos}_{\text{right}}|}{2}$$
* **Empirical Wheel Calibration (Use the Matching Formula):**
  * *Fixed-Rotations Test (Primary — e.g., $1800^\circ = 5.00$ rotations):*
    $$C_{\text{true}} = \frac{D_{\text{actual}}}{\text{actual\_rotations}}$$
  * *Fixed-Distance Verification Test (e.g., commanded $36.0\text{ in}$ drive):*
    $$C_{\text{true}} = C_{\text{current}} \times \frac{D_{\text{actual}}}{36.0}$$

### 4.3 Asymmetric Trapezoidal Ramping & Scoped Speed Floor Exemptions
* **Smooth Acceleration & Braking:** Ramp up over $80^\circ\text{--}100^\circ$ to prevent launch wheelspin on dusty tables, and ramp down over $100^\circ\text{--}145^\circ$ to prevent braking skid. Pass `stop_action=motor.COAST` when chaining a sprint directly into a line catch or line square.
* **Scoped Speed Floor Policy:**
  * **Travel Floor (`MIN_DRIVE_SPEED`, $130\text{--}160\text{ deg/s}$):** Applies to normal trapezoidal travel moves (`max_speed >= MIN_DRIVE_SPEED`) so deceleration ramps never stall short of target.
  * **Explicitly Exempt Precision Modes:** When `gyro_drive()` is called with a slow speed such as `GENTLE_SPEED` ($\le 150\text{ deg/s}$, required for **M06 Leafcutter Frenzy**), or during `line_square()` (`130` / `45 deg/s`), `drive_until_line()`, `drive_until_stall()`, and `wall_square()`, the loop is **exempt from `MIN_DRIVE_SPEED`** and floors only at `BREAKAWAY_DRIVE_SPEED` (the empirically measured chassis static breakaway speed from baseline testing). Inside `gyro_drive()`, compute `eff_min = min(MIN_DRIVE_SPEED, max_speed)`.

### 4.4 Bidirectional Time-Scaled PD Straight Tracking
* Compute CW-positive steering using true $\Delta t_{\text{ms}}$-scaled derivative damping (start at **`DRIVE_KP = 1.6`**, **`DRIVE_KD = 0.003`**, range $0.001\text{--}0.005\text{ s}$):
  $$u_{\text{steer}} = \text{clamp}\left(\text{int}\left(\left(K_p \cdot e + K_d \cdot \dot{e}\right) \cdot \text{direction}\right),\; -45,\; +45\right)$$
* Clamping steering to $[-45, +45]$ prevents violent sideways whips into **M10 (Fragile Microhabitats)**.
* **Short Precision Moves Only:** Never rely on open-loop dead reckoning past $12\text{--}15\text{ in}$ before engaging a tight mission target. Follow: **Fast Sprint $\to$ Landmark Re-Localization $\to$ Short Precision Move ($< 5\text{ in}$)**.

---

## 5. BIOGLOW™ Field Geometry & Smart Position Anchors

### 5.1 Official Table Wall & Mat Geometry
Every navigation path must reflect the actual physical layout of the BIOGLOW™ table (Field Setup Step 1 & Rule 9):
* **South (Bottom) Wall:** The mat aligns flush to the south wall. Official tables have a full four-sided perimeter wall, but practice tables may lack a south wall or have different friction; never depend on the south wall for navigation.
* **North (Top) Shared Wall:** The mat meets the shared divider wall separating opposing tables (**M05** and **M07** operate here; enforce strict `max_in` caps on north-bound drives to obey Rule 20).
* **Open West & East Mat Edges:** There are **no walls on the left or right edges of the mat**. Both sides open onto approximately $6.75\text{ in} \times 45\text{ in}$ black Home storage strips before reaching the outer table walls. Never wall-ride the west or east mat edges.
* **Table Variation Margin:** Official competition tables vary in wall construction and surface smoothness (Field Setup Note). Prioritize printed mat navigation lines and gyro/encoder feedback over wall dependencies.

### 5.2 Sensor Filtering, Invalid Data Rejection & Per-Sensor Storage
* **Reject Invalid Returns:** Discard reflection values outside $[0, 100]$ and discard invalid error codes on any optional sensor added in place of a standard device (e.g., `-1` from a Distance Sensor means *no target detected*, never $0\text{ mm}$). The standard port map in §1.1 uses all six ports, so a Distance Sensor requires giving up a Color Sensor or attachment port; do not add one without updating §1.1.
* **Median Filtering:** Take the **median of $3$ to $5$ samples** to reject single-tick glare spikes.
* **Independent Per-Sensor Storage:** Store and compute thresholds independently for `LEFT_COLOR` (`port.E`) and `RIGHT_COLOR` (`port.F`) using independent startup defaults (`DEFAULT_LEFT_WHITE`, `DEFAULT_LEFT_BLACK`, `DEFAULT_RIGHT_WHITE`, `DEFAULT_RIGHT_BLACK`).

### 5.3 Decoupled Reflection Hysteresis & Millisecond Debouncing
All three BIOGLOW™ navigation lines feature a **wide white border surrounding a black core**. Prefer `color_sensor.reflection()` over discrete `color.BLACK` matching, computing per-sensor thresholds dynamically:

$$T_{\text{black}} = R_{\text{black}} + 0.25 (R_{\text{white}} - R_{\text{black}}), \qquad T_{\text{mid}} = \frac{R_{\text{white}} + R_{\text{black}}}{2}, \qquad T_{\text{white}} = R_{\text{black}} + 0.75 (R_{\text{white}} - R_{\text{black}})$$

Decouple debounce timers from latched hysteresis state so a single dark speck followed by mid-gray mat artwork can never falsely confirm a black line:
* **Entering Black (`state == False`):** Require `ref <= T_black` continuously for **both $\ge 15\text{ ms}$ (via `time.ticks_diff`) AND $\ge 2$ samples** before latching `state = True`. Any sample $> T_{\text{black}}$ immediately resets the entry timer and sample count.
* **Exiting Black (`state == True`):** Require `ref >= T_mid` continuously for **both $\ge 15\text{ ms}$ AND $\ge 2$ samples** before clearing `state = False`.
* **White-Then-Black Gating:** Before arming black detection on a line catch or line square, confirm the white border (`ref >= T_white` continuously for $\ge 15\text{ ms}$ AND $\ge 2$ samples).

### 5.4 Pre-Match Two-Tap Calibration (`Run 0` — Rule 10 Legal)
Rule 10 grants teams pre-match setup time to calibrate sensors on any part of the mat. Maintain **one single zero-wheel-motion calibration path** in match code (line-sweep calibration belongs strictly in the separate offline Home-Mat Baseline script):
1. Matrix displays `W`: place both `port.E` and `port.F` over a white navigation border and press **Right**; capture $5$ samples ($10\text{ ms}$ apart) and store each sensor's median as $R_{\text{white}}$.
2. Matrix displays `B`: place both sensors over the black core and press **Right**; capture $5$ samples and store each sensor's median as $R_{\text{black}}$.
3. **Per-Sensor Contrast Sanity Check:** Verify $R_{\text{white}} - R_{\text{black}} \ge 30$ (`MIN_CONTRAST_GAP`) on **both** `port.E` and `port.F`.
   * **Pass:** Commit both per-sensor tables to RAM, play high chime, display **Checkmark** (`IMAGE_YES`).
   * **Fail:** Reject bad samples, restore independent per-sensor defaults, play warning tone, display **`X`** (`IMAGE_NO`).

### 5.5 Two-Pass Dual-Sensor Line Squaring with Global Segment Headings
1. **Pass 1 (Coarse Catch at `SQUARE_SPEED`, $\approx 130\text{ deg/s}$):** Execute the ownership handoff (`motor_pair.stop`), then drive each wheel independently until its sensor confirms White-then-Black (§5.3), halting each wheel with `motor.HOLD`.
2. **Pass 2 (Fine Reverse Edge Align at `FINE_SQUARE_SPEED`, $\approx 45\text{ deg/s}$, exempt from `MIN_DRIVE_SPEED`):** Reverse each wheel independently until its sensor confirms `ref >= T_mid` ($\ge 15\text{ ms}$ and $\ge 2$ samples), halting both wheels with `motor.HOLD`.
3. **Assign Known Global Line Heading (`line_heading_deg`):** Define every line heading constant as **the robot's global CW heading when both sensors are squared perpendicular to that line segment, facing the direction of Pass-1 travel**:
   * **Top-Left L-Line:** Horizontal leg $=$ `HORIZ_LINE_NORTH_DEG` ($0.0^\circ$) or `HORIZ_LINE_SOUTH_DEG` ($180.0^\circ$); angled southwest leg $=$ `TOP_LEFT_DIAG_HEADING_DEG` (measure on home mat).
   * **Top-Right L-Line:** Horizontal leg $=$ `HORIZ_LINE_NORTH_DEG` ($0.0^\circ$) or `HORIZ_LINE_SOUTH_DEG` ($180.0^\circ$); angled northwest leg $=$ `TOP_RIGHT_DIAG_HEADING_DEG` (measure on home mat).
   * **Bottom-Center Diagonal:** `BOTTOM_DIAG_LINE_HEADING_DEG` (or $+ 180^\circ$ approaching from the opposite side; measure on home mat).
   *Note:* Neither L-line on the BIOGLOW™ mat has a vertical ($\pm 90^\circ$) leg. On clean Pass-2 completion, execute rest-only gyro zeroing storing `yaw_origin_deg = wrap_angle(line_heading_deg)`. If Pass 1 or Pass 2 times out, **never overwrite `yaw_origin_deg`**—release individual motors, log failure, and return `False`.

### 5.6 Velocity-Proportional Soft-Stall Detection & Deceleration-Zone Guard (Rule 18 Safe)
Both drivetrain contact approaches (`drive_until_stall`, `wall_square`) and attachment stall guards (`AttachmentTask`) use time-scaled, velocity-proportional stall math:
* **Grace Period & Evaluation Window:** Ignore stall checks during an initial $150\text{ ms}$ startup grace period ($120\text{ ms}$ for attachments). Measure `relative_position()` progress over a **$25\text{ ms}$ window** (`STALL_WINDOW_MS`) to eliminate $1^\circ$ integer encoder quantization noise at slow speeds.
* **Dynamic Progress Threshold:** Flag a stalled window whenever observed encoder progress falls below **$35\%$ of expected progress** at the commanded speed $v_{\text{cmd}}$ ($\text{deg/s}$):
  $$\Delta_{\text{min}} = \max\left(1.0^\circ,\; 0.35 \times |v_{\text{cmd}}| \times \frac{\Delta t_{\text{ms}}}{1000.0}\right)$$
* **Deceleration-Zone Guard (Firmware-Terminated Attachments):** Because `motor.run_for_degrees()` slows down intentionally as it approaches its target, disable stall evaluation inside the final deceleration zone (`remaining <= max(15°, 0.10 * target)`) whenever `expect_stall=False`. Keep the hard `timeout_ms` watchdog active across the full stroke so a jam inside the final few degrees still aborts cleanly.
* **Millisecond Confirmation:** Confirm contact or jam only after stalled windows persist continuously for **$\ge 80\text{ ms}$** (`time.ticks_diff`), then halt immediately with `motor.HOLD`—gentle enough to protect Dual Lock and mission models under Rule 18.

---

## 6. Fail-Safes, Mission Safeguards & Diagnostics

### 6.1 Properly Typed Dual Watchdogs on Every Control Loop
Every loop must pair a wall-clock timeout (`timeout_ms` via `time.ticks_diff`) with its physically appropriate motion bound:
* **Linear Loops (`gyro_drive`, `drive_until_line`, `line_square`, `drive_until_stall`, `wall_square`):** Enforce both **`max_in`** (linear travel cap) and **`timeout_ms`**.
* **Rotational Loops (`turn_to`):** Because a pivot turn has no linear distance, enforce **`timeout_ms`** paired with **`max_wheel_deg`** derived from chassis geometry using `TRACK_WIDTH_IN` and `WHEEL_CIRCUMFERENCE_IN`:
  $$\text{max\_wheel\_deg} = \max\left(180.0^\circ,\; 2.5 \times \left(\frac{\pi \cdot \text{TRACK\_WIDTH\_IN}}{\text{WHEEL\_CIRCUMFERENCE\_IN}}\right) \times |e_{\text{init}}|\right)$$
* **Attachment Loops (`safe_attachment`, `AttachmentTask`):** Enforce target degree completion, velocity-proportional stall detection (paused inside the deceleration zone when `expect_stall=False`), and **`timeout_ms`**.

### 6.2 BIOGLOW™ Mission-Specific Coding Constraints
* **No Equipment Constraint (Confirmed: M01, M07, M09, M12 per the Requirements & Field Reference; Treated As No-Equipment Pending Verification: M04, M05, M10, M15):** The field reference confirms the official symbol only on M01, M07, M09 and M12 and says to verify other models against the printed mission cards. Until verified, apply the same conservative pull-back rule to M04, M05, M10 and M15. M13 (Keystone Species) is *team equipment* that must pass inspection, so it must also separate cleanly from the robot (see below). Every routine interacting with these models must conclude with an explicit verified pull-back or retraction so zero team equipment touches the model at match end.
* **Clean Single-Motion Release (M13 & Rule 19):** Delivering the team's Keystone Species onto the restoration platform must release cleanly in one motion without interlocking.
* **Fragile & Speed-Sensitive Models:**
  * **M06 (Leafcutter Frenzy):** Approach using the exempt `GENTLE_SPEED` profile ($\le 150\text{ deg/s}$, e.g., $120\text{--}130\text{ deg/s}$) to avoid scattering leaf fragments.
  * **M10 (Fragile Microhabitats):** Protect passive $20$-point habitats via clamped steering ($[-45, +45]$), conservative turn radii, and no parallel arm swings nearby.
  * **M04 (Lucky Leaves):** Cap attachment travel via firmware-terminated degrees so the katydid stays undisturbed inside the leaf habitat.
  * **M05 / M07 (Shared North Wall):** Enforce strict `max_in` caps on north-bound drives to obey Rule 20.

### 6.3 Light Matrix Verification & Diagnostic Scope
Track a per-run `fail_count` integer reset inside `init_run()`. Every abnormal loop exit increments `fail_count` by $1$ and logs a diagnostic code to the console.

| Light Matrix Output | Diagnostic Meaning | Required Action |
| :--- | :--- | :--- |
| **Checkmark / `0`** | Zero control-loop watchdogs, jams, or timeouts fired | Control health verified; confirm physical score visually |
| **`1` – `9` (or `!`)** | Exact count of failed verifications during the run | Inspect console log; retune landmark, threshold, or cap |
| **`X` (During `Run 0`)** | Pre-match calibration contrast check failed ($< 30$) | Per-sensor defaults active; repeat `Run 0` on clean line |

**Diagnostic Scope Notice:** A **Checkmark / `0`** verifies **control-loop execution health only** (no timeouts, missed lines, or unexpected jams occurred). It does **not** prove a mission physically scored points—human visual confirmation across cold trials remains mandatory.

---

## 7. Split Sign-Off Checklists

### 7.1 Base Library Release Checklist (Verify Once Per Library Version & Hardware Bring-Up)
- [ ] **Untethered SPIKE 3.6.1:** Zero `import app` statements; Left/Right Run Selector never depends on Center button.
- [ ] **Bench Checks Passed on Physical Hub:** (1) `bench_check_cw_sign()` confirmed `steering=+100` pivots **CW** and `raw_cw_yaw() > 0`; (2) non-awaited `motor.run_for_degrees()` confirmed eager firmware dispatch.
- [ ] **Unified CW-Positive Global Frame:** Single `yaw_origin_deg` mechanism (`init_run` applies `MAT_OFFSET_DEG`; `line_square` overwrites with `line_heading_deg`).
- [ ] **Rest-Only Gyro Reset & Real-Time PD:** `safe_reset_yaw()` uses `set_yaw_face`, `HOLD`, `motion_sensor.stable`, and polls `raw_cw_yaw()`; `DRIVE_KD` ($\approx 0.003$) and `TURN_KD` ($\approx 0.025$) scale against real $\Delta t_{\text{ms}}$ ($\text{deg/s}$).
- [ ] **Motor Ownership & Decel-Safe Arms:** Explicit `motor_pair.stop` $\leftrightarrow$ `motor.stop` handoffs; `AttachmentTask` disables stall checks inside the final deceleration zone while keeping `timeout_ms` active.
- [ ] **Headroom & Scoped Speed Floors:** Sprints $\le 650\text{ deg/s}$; `gyro_drive()` uses `eff_min = min(MIN_DRIVE_SPEED, max_speed)` so `GENTLE_SPEED` (M06), squaring, and stall crawls are exempt from `MIN_DRIVE_SPEED`.
- [ ] **Per-Sensor Calibration & Decoupled Hysteresis:** Independent `port.E` / `port.F` defaults and RAM tables; single two-tap `Run 0` path (`X` on fail); entry/exit hysteresis debounced before latching.
- [ ] **Dynamic Stall Math & Properly Typed Watchdogs:** $25\text{ ms}$ window, $35\%$ expected progress threshold, $\ge 80\text{ ms}$ confirmation; `turn_to()` uses `TRACK_WIDTH_IN` rotational wheel cap.
- [ ] **Per-Port Attachment Hold & Three-Layer Dock Dispatch:** `finish_run()` defaults attachments to `HOLD` and drive wheels to `COAST` (Home); `DOCK_MAP` connects `DOCK_APPROACHES` and `DOCK_SCORERS`.

### 7.2 Per-Mission Run Sign-Off Checklist (Verify For Every Run)
- [ ] **Absolute Headings & Line Origins:** Uses only absolute CW-positive global headings; every `line_square()` passes the matching mat segment heading constant.
- [ ] **No-Equipment Clearances:** Missions **M01, M07, M09, M12** (confirmed No Equipment) and **M04, M05, M10, M15** (treated as No Equipment until verified against the printed mission cards) conclude with verified separation from team equipment.
- [ ] **Field & Model Protections:** **M05/M07** enforce north-wall `max_in` caps; **M06** uses exempt `GENTLE_SPEED` ($\le 150\text{ deg/s}$); **M04** caps stroke; **M10** corridors clamp steering with no parallel arm motion.
- [ ] **Home Release Policy:** Non-final runs end completely inside Home (`release_drive=True`), specifying `att_*_stop=motor.COAST` only on safe passive ports; final run optionally stops in place (`is_final_run=True`) per Rule 15.
- [ ] **Cold-Run Proof (Control + Physical Score):** Achieves **both** Light Matrix **`0` / Checkmark** **and** full visually verified rulebook points across at least $5$ consecutive cold launches from the physical jig.