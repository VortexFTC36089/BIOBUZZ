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
├── MainTeleOp.java              Match drive + intake/transfer/servo
├── SoloTeleOp.java              Main TeleOp for one person: one controller does both jobs
├── SoloGamepad.java             Which button does what on that one controller
├── MainAuto.java                Autonomous from the (56, 8) start (Pedro + Ivy)
├── SecondAuto.java              Autonomous from the (56, 136) start
├── RobotBlackboard.java         Keys and typed accessors for shared OpMode blackboard state
├── IntakeSubsystem.java         Intake + transfer motors
├── IntakeTest.java              Intake + transfer test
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
| **AutoPath Bottom** | Autonomous | `MainAuto`: starts at (56, 8, 90°) and drives one line. Saves its pose for TeleOp, then the Driver Station preselects the TeleOp named in `OpModeNames.TELEOP_AFTER_AUTO` |
| **AutoPath Top** | Autonomous | `SecondAuto`: starts at (56, 136, 270°), waits, then drives. Same hand-off to TeleOp |
| **Main TeleOp** | TeleOp | Match drive + intake, transfer, servo |
| **Solo TeleOp** | TeleOp | `SoloTeleOp`: the same robot code as Main TeleOp with driving and the mechanisms on one controller, for testing with one person |
| **Test: Intake** | Test | Intake and transfer motors |
| **Test: Motor PIDF Finder** | Test | Live velocity PIDF tuner for a motor |
| **Test: Drive Directions** | Test | Spin one wheel at a time (Cross/Circle/Square/Triangle) |
| **Test: Hardware Bench** | Test | Generic motor/servo bench tester (`motor_0..3`, `servo_1..3`) |
| Pedro AutoTune | Browser | See section 6 (not a normal DS list item) |

Safe order the first time you have a robot: **Test: Drive Directions** → **Test: Intake** → **Main TeleOp** on a stand → **Main TeleOp** on the floor.

Button names are for PS5 DualSense controllers (the DualSense Edge is not supported). On the Driver Station, press **Options + Cross** to make a controller gamepad 1 and **Options + Circle** to make it gamepad 2.

Do **not** press gamepad 1 **Square** or **Circle** (drive to a pose) or run Foresight tests until Pinpoint is tuned. Those move the robot using localization.

**Main TeleOp init screen (between Init and Play).** Nothing moves here and no buttons do anything. The screen shows the start pose (where the last autonomous ended, or the default start pose if TeleOp is started on its own) and the button list.

### Main TeleOp (gamepad 1 — drive)

| Input | Action |
|---|---|
| Left stick | Forward / strafe |
| Right stick X | Turn |
| Dpad Up / Down | Drive speed +10% / -10% |
| L1 (hold) | Slow mode (30%) |
| Square | Follow a line to the bottom spot `Field.BOTTOM_SHOOT` (cancels if you move a stick) |
| Circle | Follow a line to the opposite start pose `Field.OPPOSE_POSE` (cancels if you move a stick) |
| Share (Create) | Set current heading as field-centric forward (preserves localizer pose). Field-centric drive itself has no button bound right now. |
| Cross | Toggle servo `flower` between `FlowerRamp.POSITION_A` / `POSITION_B` (both tunable in Panels; turn off with `FLOWER_SERVO_ENABLED` in `MainTeleOp`) |

### Main TeleOp (gamepad 2 — mechanisms)

| Input | Action |
|---|---|
| Cross (hold) | Intake |
| Triangle (hold) | Reverse intake |
| Square (hold) | Run transfer motor |
| Circle (hold) | Reverse transfer motor |

### Solo TeleOp (one controller)

For testing with one person. It is Main TeleOp with a different button map, so everything else in this section still applies. Pair the one controller as gamepad 1 (**Options + Cross**); gamepad 2 is ignored.

FTC has no third gamepad (an OpMode only gets `gamepad1` and `gamepad2`), so `SoloGamepad.java` turns the one controller into a made-up gamepad 1 and gamepad 2. That is the file to edit to move a button. Xbox-style button names are in brackets.

| Input | Action |
|---|---|
| Left stick, right stick X | Drive, turn |
| Dpad Up / Down | Drive speed +10% / -10% |
| Dpad Left / Right | Drive to the top / bottom angle spot (`Field.TOP_ANGLE_SHOOT` / `BOTTOM_ANGLE_SHOOT`) |
| Triangle (Y) | Drive to the top spot `Field.OPPOSE_POSE` (gamepad 1 Circle in Main TeleOp) |
| Circle (B) | Drive to the bottom spot `Field.BOTTOM_SHOOT` (gamepad 1 Square in Main TeleOp) |
| Cross (A), hold | Intake |
| L1 (left bumper), hold | Outtake: the intake backwards |
| Square (X) or L2 (left trigger), hold | Transfer |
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

A press keeps the job it started with until the button is let go, so pressing or releasing the touchpad in the middle of a hold changes nothing. Square has no touchpad job, so it always transfers.

A Cross or Circle press that starts while Options is held is ignored, so pairing a controller (Options + Cross or Options + Circle) while Solo TeleOp is running does not run the intake or send the robot to the bottom spot.

Check the touchpad once on your controller: on the Solo TeleOp init screen the `Touchpad` line must change to `HELD` while the touchpad is pressed down. If it does not, pick another button in `SoloGamepad.shiftHeld()`.

**After autonomous.** Both autos are annotated with `preselectTeleOp`, so when an autonomous ends the Driver Station switches to the TeleOp by itself and a driver only has to press Init and Play (code cannot press those). Check this once on your own Driver Station: run an autonomous, let it end, and confirm the TeleOp is selected. Which TeleOp it switches to is one line: `RobotConstants.OpModeNames.TELEOP_AFTER_AUTO`. Every OpMode needs its own name for this to work, which is why the two autos are called "AutoPath Bottom" and "AutoPath Top".

Stick signs: `forward = -left_y`, `strafe = -left_x`, `turn = -right_x`.

Pedro owns the drive motors. TeleOp calls `Constants.create(hardwareMap)`, then `follower.manual(...)` and `follower.update()` every loop. We do not write our own mecanum math.

### Game rules that affect the code (Competition Manual TU13)

- **HIVE and CELLS:** each alliance has its own HIVE with two CELLS. Only the up-facing CELL scores, and launching into it is the only allowed way to tip the HIVE (G417). Each tip swaps which CELL is up. At the start, red's up CELL is on the audience side and blue's is on the far side.
- **Target:** the CELL opening is 20 in wide by 14 in tall, tilted about 30° up, and open only on its outer end. Its center is 59.55 in above the floor. The two CELLS of one HIVE are about 31 in apart, and the red and blue HIVE centers are 25.5 in apart.
- **Wrong CELL:** deliberately launching at the bottom, sides or top of a CELL is likely STRATEGIC under G417, especially after a warning. Accidental misses are fine. Do not auto-fire at a CELL that is not up.
- **Where to shoot from:** no rule limits the shooting position. G405 (do not eject elements from the field) and G412 (stay under control) still apply.
- **4 at a time:** a robot may not control more than 4 scoring elements (G407).
- **AUTO to TELEOP (G403):** no powered movement during the 8 s transition. The TeleOp Init sets the flower servo, so wait until TELEOP begins before pressing Init.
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
