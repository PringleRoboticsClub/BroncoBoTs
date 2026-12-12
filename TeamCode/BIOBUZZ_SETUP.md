# BIOBUZZ (2026-27) Robot Code: Setup & Tuning

Branch: `prep-for-meet2`. It uses FTC SDK **12.0**, Pedro Pathing **3.0.2**, and **Panels** (tuning UI) alongside FTC Dashboard **0.5.1**.

Requires **Android Studio Narwhal 3 Feature Drop or later**, because SDK 12 uses Gradle 9.1 and AGP 8.13.2. Older Android Studio will offer to downgrade AGP. **Don't accept that.**

## 0. The robot, as the code models it

- **Shooter**: a 6000 RPM motor spins a flywheel on a **turret**. It's an underarm shooter that fires out the **back** of the robot (the intake is at the front).
- **Turret**: rotated by a goBILDA dual-mode **speed servo** used in **servo (positional) mode**. The servo drives a small gear on the big turret gear, so the turret has only **120°** of travel (±60°), centred on **home = directly back**. There's no position feedback, so the code models the angle (see section 5).
- **Hood**: a second dual-mode speed servo on the turret tilts the hood to change the ball's trajectory with distance to the hive.
- **No camera, no gate.** The turret aims from the **Pinpoint** pose only, at the **up-facing cell of our alliance's hive** (see section 5). The operator presses OPTIONS each time our hive tips.
- **Intake**: two motors. The **front** motor drives two sets of shafts that pull balls fast into the funnel. The **transfer** motor drives three sets of wheels that move the ball through the funnel and lift it into the turret. With no gate, the transfer motor runs **slowly** while intaking so balls don't reach the turret. Both run to shoot.

## 1. Driver Station robot configuration

Names must match exactly. They're defined in `config/RobotConfig.java`.

| Name | Type | Hardware |
|---|---|---|
| `frontLeft` `frontRight` `backLeft` `backRight` | goBILDA 5202/3/4 motor | drivetrain |
| `shooterMotor` | goBILDA 5202/3/4 motor | 6000 RPM flywheel motor (encoder cable required) |
| `intakeMotor` | goBILDA 5202/3/4 motor | **front** intake (shafts) |
| `transferMotor` | goBILDA 5202/3/4 motor | **funnel** wheels (lift into the turret). **New name: add it to the config.** |
| `turretServo` | Servo | goBILDA dual-mode speed servo, turret. **New.** |
| `hoodServo` | Servo | goBILDA dual-mode speed servo, hood. **New.** |
| `armLeft` `armRight` | Servo | front arm pair |
| `pinpoint` | goBILDA Pinpoint Odometry Computer (I2C) | odometry |
| `imu` | REV internal IMU | field-centric drive. Control Hub mounted on its side, label facing the robot's **right**, USB ports toward the **back**. If you remount it, update `Drivetrain.HUB_LOGO` / `HUB_USB` |

Removed from the old config: `turretMotor`, `gateServo`, `Webcam 1`. Set both dual-mode servos to **servo mode** with the goBILDA servo programmer before use.

## 2. Panels (tuning UI)

Connect to the robot Wi-Fi and open **http://192.168.43.1:8001**.

- **Configurables**: every `@Configurable` class (`Shooter`, `Turret`, `Hood`, `Intake`, `Robot`, `TurretAimer`, `FieldConfig`, the tuners, TeleOp...) is editable live. **Live edits are lost on restart, so copy final values into the code.**
- **Graph**: add numeric telemetry keys, e.g. `shooter/targetRpm`, `shooter/rpm`, `shooter/power`, `shooter/error`, `intake/frontAmps`.
- **Telemetry**: the same lines as the Driver Station.
- **Field**: the BIOBUZZ field with the robot drawn live (BIOBUZZ TeleOp, Auto, `Tune: Aim`, `Tune: Shot Table`). Blue circle and line = robot and the way its front faces. Green line = turret/shooter direction. Filled dot = the cell being aimed at, hollow dot = our hive's other cell. Select the **Pedro Pathing** preset if it isn't already selected. Red wall is on the left, audience at the bottom.
- OpModes use `Tel.create(telemetry)`, so everything also goes to the Driver Station. Only numbers passed as numbers graph.
- FTC Dashboard (`http://192.168.43.1:8080/dash`) still works for the `@Config` fields, but the tuners now report to Panels.

## 3. Bring-up order (first time on the robot)

Look for `TODO(tune)` / `TODO(measure)` / `TODO(verify)` in the code. Every one of these is a placeholder.

1. **Drive motor wiring**: robot on blocks, run `Tune: Drive Motors`.
   - Hold L1 / R1 / L2 / R2 to spin frontLeft / frontRight / backLeft / backRight. CROSS spins all four.
   - Each button must spin the wheel it names, forward.
   - **Wrong wheel:** swap those two names in the Driver Station configuration, or swap the cables.
   - **Right wheel, spinning backwards:** flip that wheel's `*_DIR` in `Drivetrain` (Pedro uses the same values).
   - **Stick test** (on the floor): left stick right strafes right; right stick right turns clockwise. TRIANGLE switches to field-centric; turning the robot counter-clockwise must make `IMU yaw` go **up**.
2. **Intake**: run `Tune: Intake`.
   - L2 = INTAKE, R2 = FEED, L1 = OUTTAKE. Each motor must move balls the right way. Flip `Intake.FRONT_REVERSED` / `TRANSFER_REVERSED` if not.
   - **Slow transfer speed:** hold L2 and feed balls. Adjust the transfer power with dpad up/down until balls reach the top of the funnel but **don't enter the turret** (`Intake.TRANSFER_INTAKE_POWER`). Test with 2 or 3 balls in a row. If no power works, this approach needs a mechanical stop.
   - **Stall thresholds:** watch `intake/frontAmps` and `intake/transferAmps` in the Graph. Note the normal peak, then jam a ball by hand. Put `FRONT_STALL_AMPS` / `TRANSFER_STALL_AMPS` between the two (dpad left/right nudges both by 0.5 A). The motor stops after the current stays above it for `STALL_TIME_SEC` (0.2 s). The first `STALL_GRACE_SEC` (0.15 s) after a start is ignored because of start-up inrush.
3. **Turret servo** (the turret must be clear of obstacles; do this with the wires attached):
   1. Run `Tune: Turret`. It starts in CALIBRATE: **raw servo positions with no limits**, so go slowly (dpad up/down = ±0.01).
   2. Point the turret directly **back** and press CIRCLE (point A). Leave `POINT_A_DEG = 180`.
   3. Move it a known angle away (measure with a protractor), press SQUARE (point B), and set `POINT_B_DEG` to its robot-frame angle (0 = forward, + = counter-clockwise from above).
   4. Copy the three `RESULT` lines into `Turret` (`SERVO_DEG_PER_TURRET_DEG`, `SERVO_HOME_POS`, `SERVO_REVERSED`). If it says the servo reaches less than ±60°, the gearing or `SERVO_HOME_POS` is wrong for 120° of travel.
   5. **Validate the limits** with `Tune: Turret Limits`: hold L1 / R1 to creep to each limit. At each end the wires must still have slack. If not, lower `Turret.HALF_RANGE_DEG` or raise `LIMIT_MARGIN_DEG` (takes effect immediately).
   6. STEP mode: set `Turret.SLEW_DEG_PER_SEC` to the turret's real speed. Time one move: `SLEW = 2 × STEP_DEG / seconds`. A wrong value makes "ready to shoot" fire too early or too late.
   7. SWEEP mode: the turret must stop at a limit and then unwind the long way. It must **never** cross the front dead zone. STICK mode: point the stick at the front and check the turret parks at a limit.
4. **Hood**: run `Tune: Hood`. Find the lowest and highest safe positions and set `Hood.MIN_POS` / `MAX_POS`. TABLE mode lets you check the table is smooth.
5. **Flywheel (Panels)**:
   1. Run `Tune: Flywheel FF Characterize` and copy the resulting `kV` and `kS` into `Shooter`.
   2. Run `Tune: Flywheel`. In Panels, graph `shooter/targetRpm` and `shooter/rpm`, and open the `Shooter` configurables card.
   3. SQUARE = step mode. After each step the tuner prints **rise time, overshoot, settling time and steady-state error**. Raise `kP` until the rise is quick without ringing. Add a little `kI` only if the steady-state error stays. `kD` only if `kP` rings.
   4. Hold R1 to feed balls: it prints the **RPM dip** per shot and the **recovery time**. A small dip and fast recovery set your shot rate.
6. **Pedro Pathing**: open the AutoTune web UI at `http://192.168.43.1:10158`. Run Mecanum Tuner, Pinpoint Tuner, Foresight Tuner in order, paste each generated config into `pedro/Constants.java`, then verify with Tests.
7. **Field + aim**:
   1. `FieldConfig` already holds the hive cell positions taken from the official manual drawings (section 5). Measure `RED_START_Y` / `BLUE_START_Y` (half the robot length). On a real field, confirm the cells with `Tune: Aim`, adjust `CELL_OFFSET_IN` / `*_HIVE_X` if needed, then set `HIVES_MEASURED = true`.
   2. Measure `TurretAimer.TURRET_X_IN` / `TURRET_Y_IN` (turret axis relative to the robot centre).
   3. Run `Tune: Aim (Pinpoint)` with the Panels Field tab open. Start on the start spot, then drive or push the robot around. The blue robot on Panels must move exactly like the real one, and the turret must keep pointing at the up cell. Tune `AIM_OFFSET_DEG` and `Turret.LEAD_SEC` until it's dead on from several spots.
8. **Shot fit**: the flywheel follows the team's measured line `rpm = 11.87297·d + 1871.9197` with d in **inches** from the turret axis to the target cell (measured in mm as `0.4674399·d_mm + 1871.9197`). It's in `Shooter.RPM_SLOPE` / `RPM_INTERCEPT`, clamped to 2200 RPM (closest shot, ~27.6 in) – 2900 RPM (farthest, ~86.6 in). The hood goes linearly from `Hood.MIN_POS` (0.30) at the closest shot to `MAX_POS` (0.80) at the farthest. To re-check or refit, use `Tune: Shot Table`: it prints recorded `d (in), rpm, hood` points.
9. **Auto poses**: the waypoints in `BioBuzzAuto` are relative to the start pose, written for RED. BLUE mirrors them around its own start pose.

## 4. Controls (`BIOBUZZ TeleOp - RED/BLUE`)

Both the driver and the operator use **Sony PS5 (DualSense) controllers**. Pairing on the Driver Station: hold **OPTIONS + CROSS** to make a controller gamepad 1, or **OPTIONS + CIRCLE** to make it gamepad 2.

**Gamepad 1 (driver)**

| Control | Action |
|---|---|
| Left stick / right stick X | field-centric drive |
| OPTIONS (hold 0.75 s) | reset field-forward heading (drive only) |

**Either gamepad (driver or operator)**

| Control | Action |
|---|---|
| L2 (hold) | **intake**: front motor full speed, transfer motor limited (`TRANSFER_INTAKE_POWER`) so balls stay out of the turret |
| L1 (hold) | **reverse** both intake motors. Overrides intake and any feed |
| R2 (hold) | **shoot**: turns the flywheel on (it stays on until the operator presses CROSS), then runs **both** intake motors once the flywheel is at speed AND the turret is on target |

A stalled intake motor stops itself after about 0.2 s of high current. Release the button and press again to restart it. Both controllers rumble three times and the lightbar goes white.

**Gamepad 2 (operator) only**

| Control | Action |
|---|---|
| CROSS | flywheel on/off (RPM comes from distance) |
| TRIANGLE | auto-aim on/off |
| SQUARE | arm deploy/stow |
| CIRCLE (hold) | force feed (skips the ready checks) |
| Right stick X | aim trim (auto-aim on) / manual turret (auto-aim off) |
| Left stick Y | hood trim |
| D-pad up/down | RPM trim ±50 |
| D-pad left | clear RPM, aim and hood trims |
| SHARE (hold 1 s) | reset the Pinpoint pose to this alliance's start pose. **Only with the robot on its start spot.** During INIT, a single press of SHARE on either gamepad does it |
| OPTIONS | our hive TIPPED: aim at its other cell (also during INIT) |

**Controller feedback (both controllers)**

| Lightbar | Meaning |
|---|---|
| Alliance colour (red/blue) | flywheel off |
| Amber | flywheel spinning up, or turret still aiming |
| Green | **ready**: holding R2 will feed now |
| Magenta | turret parked at its wiring limit. Turn the robot so the hive is behind you |
| White | an intake motor stalled |

Both controllers give one rumble blip when the robot becomes ready to shoot.

**Tuning OpModes** use gamepad 1 with the same PS names. Each one's controls are in its header comment and telemetry.

| OpMode | Purpose |
|---|---|
| `Tune: Drive Motors` | wheel names, directions, mecanum corners, IMU |
| `Tune: Intake` | per-motor power, current, transfer speed, stall thresholds |
| `Tune: Turret` | servo calibration (angle mapping), speed, wiring-dead-zone behaviour |
| `Tune: Turret Limits` | creep to each wiring limit and check slack |
| `Tune: Hood` | hood limits, and checking hood + RPM against distance |
| `Tune: Flywheel FF Characterize` | `kV` / `kS` |
| `Tune: Flywheel` | PID with step metrics and shot-recovery metrics in Panels |
| `Tune: Aim (Pinpoint)` | Pinpoint check on the Panels field, target cell and turret tracking while driving |
| `Tune: Shot Table` | distance, RPM and hood table, with copy-paste output |
| `Tune: Servo Positions` | raw positions for the arm (and a raw turret/hood poke) |

## 4b. Simple TeleOp (`Simple TeleOp`, main robot only)

Only gamepad 1 drives. Either gamepad can run the intake and shooter. The turret and hood aren't touched, and the shooter runs at a fixed power.

| Gamepad | Control | Action |
|---|---|---|
| 1 | Left stick | drive. Field-centric by default: forward is away from the driver, set at INIT |
| 1 | Right stick X | rotate |
| 1 | SHARE | switch field-centric / robot-centric |
| 1 | OPTIONS (hold 0.75 s) | reset field-forward to the way the robot faces now |
| 1 or 2 | L2 (hold) | intake (transfer limited) |
| 1 or 2 | L1 (hold) | reverse both intake motors (wins over everything) |
| 1 or 2 | R2 (hold) | shooter motor at 45% (`SimpleTeleOp.SHOOTER_POWER`) |
| 1 or 2 | D-pad up (hold) | feed: both intake motors, pushing balls into the flywheel (there's no gate) |

## 4c. Simple Auto (`Simple Auto`, main robot)

A basic autonomous with no Pedro or turret aiming:
1. Spin up the shooter at Simple TeleOp's power (45%) and wait 3 s.
2. Run both intake motors (FEED) for 5 s to shoot the preloads.
3. Stop the shooter and intake.
4. Drive forward 1 ft (12 in) on the drive-motor encoders.

It preselects `Simple TeleOp`. The encoder distance assumes goBILDA 312 RPM motors (537.7 ticks/rev) and 104 mm wheels. If 1 ft comes out wrong, set `DRIVE_TICKS_PER_REV` / `WHEEL_DIAMETER_MM`.

## 5. How aiming works

- **Field frame (inches):** origin = the corner where the **red** wall meets the **audience** wall. +x runs toward the blue wall (tile columns A→F), +y toward the far wall (rows 1→6). Heading 0 faces the blue wall, counter-clockwise positive, so 90° faces the far wall. Pedro and the Panels field view use the same frame.
- **Where the robot thinks it is:** TeleOp continues from the pose our Auto ended on. Otherwise, including after a restart or another TeleOp, it starts from the alliance **start pose**. Put the robot on its start spot before INIT, or press SHARE once it is there.
- **Start spot** (`FieldConfig.*_START_*`): back bumper against the **audience wall**, centred left-right on the 2nd tile from your alliance wall (red **B1**, blue **E1**), square to the tiles, intake facing the far wall. Red is (36, 9, 90°), blue (108, 9, 90°). `START_Y` = half the robot length: measure it. This spot is legal under G304: on your side, touching a wall, not in the loading zone, not touching a flower.
- **Hive** (Competition Manual 9.6, Figures 9-5, 9-9): one structure in the field centre. The red hive is on the red side (pivot x ≈ 59) and the blue hive on the blue side (x ≈ 85), both at y = 72. Each hive has an **audience** cell and a **far** cell (±`CELL_OFFSET_IN` ≈ 11 in from the pivot). Only the **up** cell scores, and each tip swaps which one is up. At the start, red's audience cell and blue's far cell are up. The turret aims at our up cell, and the operator presses **OPTIONS** whenever our hive tips.
- **Aim angle:** `TurretAimer` computes the direction from the turret axis to the hive in the robot frame (0 = forward, counter-clockwise positive). The shooter fires backwards, so the typical angle is near 180°. The rate of change of that angle is passed on as feedforward, and `Turret.LEAD_SEC` aims slightly ahead.
- **Distance** drives the flywheel RPM (the `Shooter.RPM_SLOPE` / `RPM_INTERCEPT` line, clamped to `MIN_SHOT_RPM`–`MAX_SHOT_RPM`) and the hood position (`Hood.MIN_POS` → `MAX_POS` over the same span).
- **Ready to shoot:** flywheel within tolerance for `READY_HOLD_SEC`, turret within `Robot.AIM_TOLERANCE_DEG` of target and not parked at a limit. Once feeding starts, it keeps feeding while the flywheel stays within `FEED_HOLD_TOLERANCE_RPM`, because each ball dips the speed.
- Shots **don't** compensate for the robot's own velocity yet. Shoot while nearly stopped.

## 6. Turret wiring safety

- Travel is 120°, centred on home (directly back): robot-frame `[120°, 240°]`, minus `LIMIT_MARGIN_DEG`. Everything outside that (front and both sides) is the dead zone, so the driver must keep the robot's back roughly toward the hive.
- Any requested angle resolves to an equivalent angle inside the range, nearest to the current one. If the hive is in the dead zone, the turret parks at the nearer limit and telemetry shows a warning. When the hive comes out the other side, the turret unwinds the long way, never through the wires.
- The servo command is always clamped inside the limits.
- The servo gives **no feedback**, so `turret/angleDeg` is a model: the command, rate-limited to `SLEW_DEG_PER_SEC`. If the turret physically collides or the servo skips, the model won't know.
- The turret homes to directly back at every INIT. Make sure nothing blocks it.
- Unit tests: `./gradlew :TeamCode:testDebugUnitTest` (`TurretSafetyTest`, `FieldConfigTest`, `ShotFitTest`, `StallDetectorTest`, `InterpLUTTest`).
