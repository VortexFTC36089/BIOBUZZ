# BIOBUZZ robot code

Fork of FIRST’s official [FtcRobotController](https://github.com/FIRST-Tech-Challenge/FtcRobotController) SDK **12.0** (BIOBUZZ 2026–2027), plus this team’s OpModes and **Pedro Pathing 3.0.2** with **Ivy 1.1.1**.

All team Java lives in `TeamCode/`. Do not edit `FtcRobotController/` except when upgrading the SDK.

This file is the only team guide. Official references:

- FTC: https://ftc-docs.firstinspires.org
- Pedro: https://pedropathing.com
- Pedro Quickstart: https://github.com/Pedro-Pathing/Quickstart

---

## 1. Hardware (Robot Controller config)

Use these names exactly. They are stored in `RobotConstants`.

| Device | Type | Config name |
|---|---|---|
| Front left drive | Motor | `left_front` |
| Front right drive | Motor | `right_front` |
| Back left drive | Motor | `left_back` |
| Back right drive | Motor | `right_back` |
| Intake | Motor | `intake` |
| Transfer | Motor | `transfer` |
| Left outtake | Motor | `outtake_left` |
| Right outtake | Motor | `outtake_right` |
| Outtake gate | Servo | `outtake_gate` |
| Turret left | CR Servo | `turretServoLeft` |
| Turret right | CR Servo | `turretServoRight` |
| Turret encoder | REV Through Bore Encoder V2, cable in the **encoder socket of the `right_front` motor port** | none (read through the motor named by `Turret.ENCODER_PORT`; the Main TeleOp init screen shows which port really counts) |
| Flower servo | Servo | `flower` |
| goBILDA Pinpoint | I2C | `pinpoint` |

Pinpoint wiring (from Pedro docs):

- Plug into an **I2C port other than 0** (port 0 is the Control Hub IMU)
- Sticker / ports face **up**
- Forward pod → Pinpoint **X**, strafe pod → Pinpoint **Y**

---

## 2. First-time setup

1. Install [Android Studio](https://developer.android.com/studio) (Narwhal 3 or newer).
2. Open **this folder** (the one with `settings.gradle`). Let Gradle sync.
3. Create the configuration on the Robot Controller with the names above.
4. Connect the Robot Controller and Run the `TeamCode` configuration.

Terminal build (Java 17):

```bash
export JAVA_HOME="/Users/deepakpattapu/Library/Java/JavaVirtualMachines/ms-17.0.17/Contents/Home"
./gradlew :TeamCode:assembleDebug
```

You will mostly edit Java under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`. You do not need to know all of Android.

---

## 3. Files

Team code is one package. The only extra folder is `pedroPathing/`, which holds Pedro’s official tuner files.

```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
├── RobotConstants.java          Hardware names, powers, PIDF gains, field targets
├── MainTeleOp.java              Match drive + intake/transfer/outtake/servo/turret
├── SoloTeleOp.java              Main TeleOp for one person: one controller does both jobs
├── SoloGamepad.java             Which button does what on that one controller
├── MainAuto.java                Autonomous from the (56, 8) start (Pedro + Ivy)
├── SecondAuto.java              Autonomous from the (56, 136) start: shoot, then path
├── RobotBlackboard.java         Keys and typed accessors for shared OpMode blackboard state
├── IntakeSubsystem.java         Intake + transfer motors
├── IntakeBallCounter.java       Counts balls from bumps in the intake motor current (TeleOp)
├── IntakeFullDetector.java      Old full check (current stays high); only the tuner uses it
├── OuttakeSubsystem.java        Dual velocity-controlled outtake motors
├── TurretSubsystem.java         Two-servo turret aimed from the Pedro pose
├── IntakeTest.java              Intake + transfer test
├── OuttakeTest.java             Outtake RPM test
├── MotorPidfFinder.java         Change a motor's velocity PIDF live from the gamepad
├── DrivetrainDirectionTest.java Spin one wheel at a time
├── ToggleButton.java            Press-once helper
└── pedroPathing/                Constants, Tuning, AutoTune procedures
```

| File | Open this when… |
|---|---|
| `RobotConstants.java` | You need a hardware name or a power number |
| `MainTeleOp.java` | You want to change driver controls |
| `IntakeSubsystem.java` | You want to change intake behavior |
| `pedroPathing/Constants.java` | You finished an AutoTune and have numbers to paste |

SDK samples stay in `FtcRobotController/.../external/samples/` and are already `@Disabled`.

---

## 4. Driver Station OpModes

| Name | Group | What it does |
|---|---|---|
| **AutoPath Bottom** | Autonomous | `MainAuto`: starts at (56, 8, 90°) and drives one line. Saves its pose and the turret zero for TeleOp, then the Driver Station preselects the TeleOp named in `OpModeNames.TELEOP_AFTER_AUTO` |
| **AutoPath Top** | Autonomous | `SecondAuto`: starts at (56, 136, 270°), shoots, then drives. Same hand-off to TeleOp |
| **Main TeleOp** | TeleOp | Match drive + intake, transfer, outtake, servo, turret |
| **Solo TeleOp** | TeleOp | `SoloTeleOp`: the same robot code as Main TeleOp with driving and the mechanisms on one controller, for testing with one person |
| **Test: Intake** | Test | Intake and transfer motors |
| **Test: Outtake** | Test | Dual outtake motors at `Outtake.TARGET_RPM` |
| **Test: Motor PIDF Finder** | Test | Live velocity PIDF tuner for the shooter motors |
| **Test: Drive Directions** | Test | Spin one wheel at a time (Cross/Circle/Square/Triangle) |
| **Test: Hardware Bench** | Test | Generic motor/servo bench tester (`motor_0..3`, `servo_1..3`) |
| Pedro AutoTune | Browser | See section 6 (not a normal DS list item) |

Safe order the first time you have a robot: **Test: Drive Directions** → **Test: Intake** → **Main TeleOp** on a stand → **Main TeleOp** on the floor.

Button names are for PS5 DualSense controllers (the DualSense Edge is not supported). On the Driver Station, press **Options + Cross** to make a controller gamepad 1 and **Options + Circle** to make it gamepad 2.

Do **not** press gamepad 1 **Square** or **Circle** (drive to a pose) or run Foresight tests until Pinpoint is tuned. Those move the robot using localization.

**Main TeleOp init screen (between Init and Play).** Nothing moves here and the turret servos are unpowered. No buttons do anything here. The screen shows the start pose the turret will aim from (where the last autonomous ended, or the default start pose if TeleOp is started on its own). It also shows the live turret angle and encoder ticks, and lists every motor port whose encoder count has changed since Init: turn the turret by hand and the port named by `Turret.ENCODER_PORT` must appear in that list (if another port appears instead, the turret is reading the wrong port and cannot aim). One full turn by hand must read 360°. Straight after an autonomous the turret zero is kept from that autonomous, so the turret shows its real angle and does not have to be touched; otherwise it is zeroed at Init, so it must point straight forward then and read 0.0. Turning it left by hand must make the angle go up. The turret starts moving by itself on Play.

### Main TeleOp (gamepad 1 — drive)

| Input | Action |
|---|---|
| Left stick | Forward / strafe |
| Right stick X | Turn |
| Dpad Up / Down | Drive speed +10% / -10% |
| L1 (hold) | Slow mode (30%) |
| Square | Follow a line to the bottom shooting spot `Field.BOTTOM_SHOOT` (cancels if you move a stick) |
| Circle | Follow a line to the opposite start pose `Field.OPPOSE_POSE` (cancels if you move a stick) |
| Dpad Left / Right, Square, Circle | If that spot has its own RPM in `RobotConstants.ShotSpots` (all 0 now, meaning none), also switch the flywheels to it until the robot is more than `RELEASE_DISTANCE_INCHES` from it |
| Share (Create) | Set current heading as field-centric forward (preserves localizer pose for turret). Field-centric drive itself has no button bound right now. |
| Cross | Toggle servo `flower` between `FlowerRamp.POSITION_A` / `POSITION_B` (both tunable in Panels; turn off with `FLOWER_SERVO_ENABLED` in `MainTeleOp`) |

### Main TeleOp (gamepad 2 — mechanisms)

| Input | Action |
|---|---|
| Cross (hold) | Intake |
| Triangle (hold) | Reverse intake |
| Square (hold) | Run transfer motor |
| Circle (hold) | Reverse transfer motor |
| (none, automatic) | Both controllers buzz once when the intake is full (4 balls), and the intake button then does nothing until a shot starts. See **Intake-full buzz** and **Intake lock** below |
| (none, automatic) | Outtake motors run from Play until Stop, at the speed `ShooterRPMTable` gives for the distance to the hive |
| L2 (hold) | Open outtake gate (closes on release; ignored while R1 shoot is running) |
| R1 (hold) | Run `shootBalls` over and over while held (wait up to `Auto.SPIN_UP_TIMEOUT_MS` for the flywheels → wait up to `Turret.AIM_WAIT_TIMEOUT_MS` for the turret to be aimed, only while it is tracking → open gate → feed → close gate). Releasing stops the feed |
| (none, automatic) | Turret aims at the hive from Play on, top or bottom side picked from the robot's Y (`Turret.TOP_TARGET_*` / `BOTTOM_TARGET_*`) |
| Dpad Up | Turret: face straight ahead on the robot and hold that. Also clears a turret fault stop and retries |
| Dpad Down | Turret: track the hive (encoder angle + hive position; the robot's field Y picks the top or bottom side). Also clears a turret fault stop and retries |
| Dpad Left / Right (hold) | Turret: move left / right by hand at `Turret.JOG_POWER`; stops where it is when released and stays in manual until Dpad Up or Down. Works even when the encoder does not. Direction check: Dpad **Left** must turn the turret **left** (counterclockwise from above) and make `Turret measuredAngleDeg` go **up** |

### Solo TeleOp (one controller)

For testing with one person. It is Main TeleOp with a different button map, so everything else in this section still applies. Pair the one controller as gamepad 1 (**Options + Cross**); gamepad 2 is ignored.

FTC has no third gamepad (an OpMode only gets `gamepad1` and `gamepad2`), so `SoloGamepad.java` turns the one controller into a made-up gamepad 1 and gamepad 2. That is the file to edit to move a button. Xbox-style button names are in brackets.

| Input | Action |
|---|---|
| Left stick, right stick X | Drive, turn |
| Dpad Up / Down | Drive speed +10% / -10% |
| Dpad Left / Right | Drive to the top / bottom angle shot (`Field.TOP_ANGLE_SHOOT` / `BOTTOM_ANGLE_SHOOT`) |
| Triangle (Y) | Drive to the top spot `Field.OPPOSE_POSE` (gamepad 1 Circle in Main TeleOp) |
| Circle (B) | Drive to the bottom shooting spot `Field.BOTTOM_SHOOT` (gamepad 1 Square in Main TeleOp) |
| Cross (A), hold | Intake |
| L1 (left bumper), hold | Outtake: the intake backwards |
| Square (X) or L2 (left trigger), hold | Transfer |
| R2 (right trigger), hold | Shoot balls: the automatic sequence that is on gamepad 2 R1 in Main TeleOp |
| R1 (right bumper), hold | Slow mode |
| Share (Create) | Reset the pose to (1.5, 67.5, 0°) |

Triangle, Circle and Dpad Left / Right make the robot drive by itself on one press. Moving a stick cancels.

The other Main TeleOp jobs are still there: **hold the touchpad down**, then press the button the job has in Main TeleOp.

| Touchpad held, then | Action |
|---|---|
| Triangle | Align the chassis to the hive on/off |
| Cross | Flower servo A/B |
| R2 (hold) | Twitch the flower servo |
| Circle (hold) | Reverse transfer |
| L2 (hold) | Open the outtake gate |
| Dpad Up / Down | Turret straight ahead / track the hive |
| Dpad Left / Right (hold) | Move the turret left / right by hand |

A press keeps the job it started with until the button is let go, so pressing or releasing the touchpad in the middle of a hold changes nothing. Square has no touchpad job, so it always transfers: to feed by hand, hold Square, hold the touchpad and pull L2.

The turret lines on the driving screen name the Main TeleOp buttons ("Dpad Left/Right moves it"). In Solo TeleOp those need the touchpad; Dpad Left / Right alone drive the robot.

A Cross or Circle press that starts while Options is held is ignored, so pairing a controller (Options + Cross or Options + Circle) while Solo TeleOp is running does not run the intake or send the robot to the bottom spot.

Check the touchpad once on your controller: on the Solo TeleOp init screen the `Touchpad` line must change to `HELD` while the touchpad is pressed down. If it does not, pick another button in `SoloGamepad.shiftHeld()`.

The turret is the goBILDA Gear-Driven Turret (2.75:1 Ratio, 105mm ID) driven by two continuous-rotation servos and measured by a REV Through Bore Encoder V2 geared to the turret ring (`Turret.ENCODER_TO_TURRET_RATIO`, measure it with the one-full-turn check on the init screen). Both servos are mounted on the same side, facing the same way, so their direction flags must always match. In Main TeleOp the turret aims continuously from `follower.pose()` every loop, so it tracks while the chassis moves, and picks the top or bottom hive side from the robot's Y position (`Turret.SIDE_SWITCH_Y_INCHES` with a small hysteresis band). All eight motor ports are in use, so the encoder has no port of its own: its quadrature cable plugs into the encoder socket of a motor port that does not use its own encoder (currently `right_front`) and the code reads the count through that motor (`Turret.ENCODER_PORT`). That name must match the wiring: if it does not, the measured angle never changes, and the turret is stopped with "TURRET STOPPED: ENCODER NOT COUNTING" instead of aiming. If the cable is in a different motor's encoder socket, put that motor's config name there; never use the transfer or outtake ports. The encoder is relative, so "straight forward" has to be recorded once. In a match that happens in autonomous: point the turret straight forward before pressing Play on the autonomous, and its encoder count at that moment is saved for TeleOp, which keeps that zero even if the turret moved during autonomous. If TeleOp is started on its own, the turret is zeroed at Init instead: it must point straight forward then. It is never re-zeroed on Play, so a turret nudged after Init is still measured correctly. `Turret.ENCODER_TO_TURRET_RATIO` is turret turns per encoder turn (currently 8192 / 22582.4, so one full turret turn is 22582.4 ticks), and `Turret.ENCODER_REVERSED` flips the sign if turning the turret counterclockwise makes `Turret measuredAngleDeg` go down. The encoder and both servo pinions spin opposite to the turret ring, so `ENCODER_REVERSED`, `SERVO_LEFT_REVERSED` and `SERVO_RIGHT_REVERSED` are all `true`; a turret that turns the SAME way as the chassis instead of staying on the hive means all three are wrong together. The subsystem also watches itself: if the encoder moves against a sustained commanded power (servo flags wrong) it flips the servo direction at run time and shows "SERVO DIRECTION AUTO-FLIPPED" with the flag value to set, and if the servos are driven hard for half a second and the encoder count never changes (cable out, wrong port, turret blocked) it stops the servos and shows "TURRET ENCODER NOT COUNTING" until gamepad 2 Dpad Down. `MainAuto`, `SecondAuto` and `TestAuto` also aim the turret (`TURRET_ENABLED` in each), and wait for it before shooting. The pose the turret aims from in TeleOp comes from the last autonomous (the autos save it) or the default start pose, and is shown on the init screen.

**Intake-full buzz (ball counting).** In Main TeleOp and Solo TeleOp the robot counts the balls it picks up from the intake motor current (`IntakeBallCounter`): every ball going in makes a short bump in the current, and every bump of at least `Intake.BALL_RISE_AMPS` above the intake's normal current counts as one ball. Both controllers give a short buzz per ball, and a long buzz at 4 (`FULL_BALL_COUNT`); the intake button then does nothing until you shoot, open the gate by hand, or reverse the intake. The count is kept between presses of the intake button and goes back to 0 when a shot starts.

Tuning `BALL_RISE_AMPS` (live in Panels, under RobotConstants > Intake):

1. Main TeleOp, robot empty, flywheels as usual. Hold intake and feed ONE ball. Watch `Intake bumps`: the newest entry is that ball, e.g. `+0.80A/150ms`. Do this for 4 to 6 balls and note the SMALLEST height.
2. Hold the intake for a few seconds with NO ball. `biggest uncounted` on the same line is the noise. Shoot (R1) to clear the count first.
3. Set `BALL_RISE_AMPS` about halfway between the noise and the smallest ball bump (for example noise 0.15, smallest ball 0.60 -> 0.35).
4. Check: feed 4 balls in one press, then again one per press. It must buzz once per ball and lock at exactly 4.
   - Counts 2 for one ball: raise `BALL_GAP_MS` (the two entries in `Intake bumps` show how far apart).
   - Misses a ball: lower `BALL_RISE_AMPS`; if the bump is shorter than 40 ms, lower `BALL_MIN_MS`.
   - Locks while a ball is just slow to go through (`Intake balls` says `a ball is stuck`): raise `BALL_STUCK_MS`.
5. Copy the values into `RobotConstants.java` (Panels edits are lost when the app restarts) and set `BALL_BUZZ_EACH` to false if the per-ball buzz is distracting.

`FULL_BUZZ_ENABLED` = false turns the counting off; `FULL_LOCK_ENABLED` = false keeps the buzz but never locks.

**Old method (kept for reference).** In Main TeleOp and Solo TeleOp both controllers buzz once when the intake is full: 4 balls, the most a robot may hold (G407). There is no ball sensor. With 4 balls on board the last one cannot move on, so the intake motor strains against it and pulls more current, and `IntakeFullDetector` watches that current. It buzzes when the current has stayed at or above `Intake.FULL_CURRENT_AMPS` for `Intake.FULL_HOLD_MS` without a break. The current is only watched while the intake is pulling in with the gate closed and no shot running, and the first `Intake.FULL_STARTUP_IGNORE_MS` after the intake starts are ignored (a motor pulls a burst of current while it gets up to speed). It buzzes again only after the intake button was let go or the current dropped. It cannot count balls: anything that holds the intake back for that long, such as a ball stuck in the rollers, buzzes too.

`FULL_CURRENT_AMPS` (4.0), `FULL_HOLD_MS` (300) and `FULL_STARTUP_IGNORE_MS` (400) are guesses until measured on the robot. The quick way is the OpMode **Test: Intake Full Tuner**, which measures the current and works the three values out:

1. Robot standing still and empty, 4 balls next to it, gamepad 1. Set `Transfer runs with the intake` (Square) to the way you intake in a match.
2. Press Cross with no ball near the intake. The intake runs by itself for 3 seconds and stops.
3. Put one ball touching the intake and press Cross. Do the same for balls 2, 3 and 4. With the 4th ball the intake strains for the whole 3 seconds: that is the current the robot has to recognise.
4. The screen shows each run (`settled` current and `peak`) and, after the 4-ball run, the three values with what they were measured from. It has already checked them against every run with the real detector.
5. R1 puts the values to use until the robot app restarts, so you can try them in Main TeleOp straight away. Type them into `RobotConstants.java` (class `Intake`) to keep them.
6. For a better result take all balls out (Triangle hold reverses the intake) and do the five runs again: every run counts. Circle deletes the last run, Back/Share deletes all.

If the screen says `CANNOT TELL 4 BALLS FROM 3`, the 4th ball does not strain the intake enough for this to work: set `Intake.FULL_BUZZ_ENABLED` to false. The tuner measures current, not RPM: the code does not read an encoder on the intake motor, and the current needs none. It goes up exactly when the motor is slowed down.

By hand, in Main TeleOp, the same thing is:

1. Run Main TeleOp and hold the intake button. The Driver Station shows `Intake current`.
2. Feed 3 balls one at a time, then read the current while the intake keeps running.
3. Feed the 4th ball, keep holding, and read the current again. It must be clearly higher and stay there. If it is not, the motor cannot tell that the intake is full: set `Intake.FULL_BUZZ_ENABLED` to false.
4. In Panels, set `FULL_CURRENT_AMPS` about halfway between the two numbers.
5. If it buzzes while a ball only passes through, raise `FULL_HOLD_MS` above the `longest so far` time on the `Intake full` line. If the buzz comes too late, lower it.
6. If it buzzes right after the button is pressed with no balls in the robot, raise `FULL_STARTUP_IGNORE_MS`.
7. Copy the values into `RobotConstants.java`. Panels edits are lost when the Robot Controller app restarts.

Reading the current takes a few milliseconds of each loop while the intake is pulling in. `Intake.FULL_BUZZ_ENABLED` = false turns the buzz and the reading off.

**Intake lock.** From the moment the controllers buzz for a full intake, the intake button does nothing, so a 5th ball cannot be picked up. The Driver Station shows `Intake lock: LOCKED`. The button works again as soon as the balls start leaving:

- the shoot button is pressed (gamepad 2 R1), or
- the gate is opened by hand (gamepad 2 L2), or
- the intake is reversed (gamepad 2 Triangle).

Then the count starts over: the intake runs until the detector reports full again. Transfer, reverse intake and the shoot sequence are never locked. Like the buzz, the lock cannot count balls, so a ball stuck in the rollers locks the intake too; reverse the intake to free it. If the intake locks with fewer than 4 balls on board, `FULL_CURRENT_AMPS` is too low (see the steps above). `Intake.FULL_LOCK_ENABLED` = false in Panels frees the intake right away and keeps the buzz.

**After autonomous.** Both autos are annotated with `preselectTeleOp`, so when an autonomous ends the Driver Station switches to the TeleOp by itself and a driver only has to press Init and Play (code cannot press those). Check this once on your own Driver Station: run an autonomous, let it end, and confirm the TeleOp is selected. Which TeleOp it switches to is one line: `RobotConstants.OpModeNames.TELEOP_AFTER_AUTO`. Every OpMode needs its own name for this to work, which is why the two autos are called "AutoPath Bottom" and "AutoPath Top".

Stick signs: `forward = -left_y`, `strafe = -left_x`, `turn = -right_x`.

Pedro owns the drive motors. TeleOp calls `Constants.create(hardwareMap)`, then `follower.manual(...)` and `follower.update()` every loop. We do not write our own mecanum math.

### Game rules that affect the code (Competition Manual TU13)

- **HIVE and CELLS:** each alliance has its own HIVE with two CELLS. Only the up-facing CELL scores, and launching into it is the only allowed way to tip the HIVE (G417). Each tip swaps which CELL is up. At the start, red's up CELL is on the audience side and blue's is on the far side.
- **Target:** the CELL opening is 20 in wide by 14 in tall, tilted about 30° up, and open only on its outer end. Its center is 59.55 in above the floor. The two CELLS of one HIVE are about 31 in apart, and the red and blue HIVE centers are 25.5 in apart.
- **Wrong CELL:** deliberately launching at the bottom, sides or top of a CELL is likely STRATEGIC under G417, especially after a warning. Accidental misses are fine. Do not auto-fire at a CELL that is not up.
- **Where to shoot from:** no rule limits the shooting position. G405 (do not eject elements from the field) and G412 (stay under control) still apply.
- **4 at a time:** a robot may not control more than 4 scoring elements (G407).
- **AUTO to TELEOP (G403):** no powered movement during the 8 s transition. The TeleOp Init sets the flower servo, so wait until TELEOP begins before pressing Init. Stop the flywheels and turret at the end of AUTO.
- **AUTO sides (G402):** red owns columns A–C and blue owns D–F. Entering the other side in AUTO is risky.
- **Not in the manual:** how many POLLEN it takes to tip a HIVE. Measure it on a real HIVE.

---

## 5. Pedro in one paragraph

Pedro is a library that knows where the robot is (Pinpoint) and can drive from sticks or follow paths. Create a follower with `Constants.create(hardwareMap)`. Call `follower.update()` every loop. Pose **x/y are inches**, **heading is radians**. On the field, **+X is forward** and **+Y is left**.

This is Pedro **3.0.2** (`com.pedropathing:revhub:3.0.2` + `com.pedropathing:tuning:1.0.0` + `com.pedropathing.ivy:pedro:1.1.1`). It is not the old 2.x `FollowerBuilder` API.

---

## 6. Tuning checklist (do this before match autos)

AutoTune is a webpage on the Robot Controller. Procedures are registered in `pedroPathing/Tuning.java`.

On a laptop connected to Robot Controller Wi-Fi, open:

**http://192.168.43.1:10158**

Then run the tuners **in this order**. After each one, paste the generated Java into `pedroPathing/Constants.java`. Do not invent offsets or Foresight numbers.

### Before you start

- [ ] Config names match the table in section 1
- [ ] Pinpoint on I2C **≠ port 0**, sticker up, pods in X/Y correctly
- [ ] Battery charged; room to push and drive the robot

### 1. Mecanum directions

Docs: https://pedropathing.com/docs/pathing/tuning/drivetrain/mecanum

- [ ] Run **Mecanum Tuner**
- [ ] Enter `left_front`, `right_front`, `left_back`, `right_back`
- [ ] For each wheel, mark forward or reversed
- [ ] Paste `MecanumConfig` into `Constants.java`

### 2. Pinpoint localization

Docs: https://pedropathing.com/docs/pathing/tuning/localization/pinpoint

- [ ] Run **Pinpoint Tuner**
- [ ] Name: `pinpoint` · pick Four Bar, Swing Arm, or Custom
- [ ] Push **forward** when asked, then **left** (+Y is left)
- [ ] Spin ~180° counterclockwise in place for offsets
- [ ] Paste `PinpointConfig` into `Constants.java`
- [ ] **Tests → Pose** or **Localization**: walk the robot; numbers should match the field

Zeros in the repo are placeholders only.

### 3. Foresight (path following)

Docs: https://pedropathing.com/docs/pathing/tuning/foresight

- [ ] Localization looks sane
- [ ] Clear, flat space — the robot drives itself
- [ ] Run **Foresight Tuner**
- [ ] Paste `ForesightConfig` over the starter `0.3` / `0.1` gains

### 4. Prove it, then match-ready leftovers

- [ ] **Tests → Hold** (resists being pushed)
- [ ] **Tests → Line** (forward and back on tape)
- [ ] **Tests → Curve** if you will use curves
- [ ] `Main TeleOp`: robot-centric drive, slow mode, and the start pose on the init screen is right
- [ ] Measure a real start pose (inches + heading)
- [ ] Replace `RobotConstants.Field.START_POSE` / `OPPOSE_POSE` with measured poses before using gamepad 1 **Square** / **Circle**
- [ ] Confirm intake direction on real game pieces

---

## 7. Adding code

Put new OpModes and mechanisms next to `MainTeleOp.java`. Add hardware names to `RobotConstants`. Pedro numbers go in `pedroPathing/Constants.java`.

Never hardcode `"left_front"` or `0.8` in an OpMode.

### Naming

| Thing | Style | Example |
|---|---|---|
| Class | PascalCase | `IntakeSubsystem` |
| Method | camelCase | `toggleIntake()` |
| Constant | UPPER_SNAKE | `INTAKE_POWER` |
| OpMode `name` | Short DS label | `"Main TeleOp"` |
| OpMode `group` | `RobotConstants.OpModeGroups` | `TELEOP`, `TEST`, `AUTO` |

### Subsystems

- Constructor takes `HardwareMap`
- Device name comes from `RobotConstants`
- Public methods say intent (`intake()`, `stop()`), not raw `setPower`
- `update()` writes hardware each loop if needed
- `stop()` is always safe to call from OpMode `stop()`
- Do not `hardwareMap.get` the drive motors in TeleOp — Pedro already owns them

### Comments

1. Class Javadoc: what it is, how it fits the robot, hardware it assumes
2. Public method Javadoc: purpose, parameters, units, side effects
3. Inline comments explain *why* (signs, deadzones, hardware quirks)
4. Section headers in long `loop()` methods
5. `// TODO(team): ...` on anything a human must measure

---

## License

SDK code stays under FIRST’s license in `LICENSE`. Team files in `TeamCode/` are for this team’s robot.
