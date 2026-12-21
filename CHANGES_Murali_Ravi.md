# Changes on `Murali&Ravi` (step 1: clear bugs)

Date: 2026-12-10. Commit `8cc2a55`.

Status: the app builds (`./gradlew :TeamCode:assembleDebug`). The shooting fix was also checked on a PC with fake motors. **Nothing has been run on the robot yet.**

## What changed

| # | Problem | Fix | File |
|---|---|---|---|
| 1 | TeleOp's flywheel "at speed" check could never be true, because setting the target every loop reset it | State now comes from the measured wheel speed | `OuttakeSubsystem.java` |
| 2 | R1 fed balls without waiting for the flywheels or the turret | Now waits for both, with time limits | `MainTeleOp.java` |
| 3 | `2_Tip_Auto` saved `0` as the turret zero, which TeleOp then used | Saves the real encoder count, like the other autos | `TestAuto.java` |
| 4 | `ENCODER_TO_TURRET_RATIO` did nothing | The turret now uses it | `TurretSubsystem.java`, `RobotConstants.java` |
| 5 | Square and Circle drove to each other's spots | Square = bottom shooting spot, Circle = far pose | `MainTeleOp.java` |
| 6 | Flower twitch never moved (both positions `0.47`) | New `FlowerRamp.TWITCH_POSITION = 0.50` | `RobotConstants.java`, `MainTeleOp.java`, `TestAuto.java` |
| 7 | `2_Tip_Auto` built its second path from the start pose, not from where the robot was | Taken from Meet-3: straight line from the shooting spot to point 2, wait cut from 750 ms to 100 ms | `TestAuto.java` |
| 8 | TeleOp used the untested physics calculator, while autonomous used the table | `USE_SHOOTER_CALCULATOR = false`: both now use `ShooterRPMTable`, which currently gives 2170 RPM everywhere | `RobotConstants.java` |

`README.md` is updated for items 2, 4 and 5.

### Things drivers will notice

- **R1:** the first ball leaves once the wheels are up to speed and the turret is aimed. If either never happens, it still fires after the time limit (3 s for wheels, 0.75 s for aim).
- **R1 timing:** speed and aim are checked before each feed, not during it.
- **Square and Circle** are the opposite of what drivers may have practised.

### Behaviour kept the same

- The turret's counts per turn is still 22582.4. It is just adjustable now.
- The autos' flower pickup position (`POSITION_C = 0.47`) is unchanged.

## Test on the robot

Do these with the robot on blocks first.

- [ ] Main TeleOp init: turn the turret one full turn by hand. It should read about 360°.
- [ ] Hold gamepad 2 R1 right after Play: no feed until the wheels are at speed.
- [ ] Gamepad 1 R2: the flower twitches. Check `0.50` does not strain the mechanism.
- [ ] On the floor, with space: Square drives to the bottom spot, Circle to the far pose.
- [ ] Run `2_Tip_Auto`, then Main TeleOp: the init screen's turret angle matches where the turret really points.
- [ ] Watch the new second path in `2_Tip_Auto`. The robot turns from 90° to about 176° as it starts.

## What the manual (TU13) says

The manual was read on 2026-12-11. It confirms most of the plan, with these changes:

**Confirmed**
- Each alliance has its own HIVE with two CELLS. Only the up-facing CELL scores, and launching into it is the only way to tip (G417).
- Target height is 59.55 in, as in `ShooterCalculator`. HIVE centers are 25.5 in apart, which matches its Y values (59.25 and 84.75).
- 4 elements at a time (G407).
- No rule limits where you shoot from.

**New or changed**
1. **Wrong CELL can be a foul.** Deliberately launching at the bottom, sides or top of a CELL is likely STRATEGIC after a warning (G417). Accidental misses are fine. The code does not know which CELL is up, and the target moves about 15 in when the HIVE tips. The "hive tipped" button matters more than I first said, and the turret should not auto-fire when unsure.
2. **Our turret targets are probably not the two CELLS.** `TOP (60, 94)` and `BOTTOM (52, 53)` are 41 in apart in Y, which fits neither the CELL spacing (about 31 in) nor the HIVE spacing (25.5 in). They look like one point per HIVE, picked by robot Y. Please confirm what top and bottom mean.
3. **The CELL opens outward, tilted 30° up.** It is 20 in wide, 14 in tall and 12 in deep. Aim tolerance is about ±9° at 60 in and about ±5° at 120 in.
4. **G403:** no powered movement between AUTO and TELEOP. Main TeleOp Init sets the flower servo, so press Init after TELEOP begins. Stop the flywheels and turret at the end of AUTO.
5. **G402:** red owns columns A–C and blue owns D–F in AUTO. Check which side the Meet-3 `OPPOSE_POSE` is on.
6. **Y = 148 is outside the 144 in field.** The Meet-3 poses (`OPPOSE_POSE`, `TOP_ANGLE_SHOOT`) need the position tracking checked first.
7. **Not in the manual:** how many POLLEN tip a HIVE. Measure it. A tip is worth 20 points, and POLLEN left in the up CELL is worth 2 each.

Also: the README said both autos drive the turret. They do not (`TURRET_ENABLED = false`). The README is fixed, and has a new rules section.

Do not commit `BIOBUZZ_Competition_Manual_TU13.pdf` (7 MB) by accident.

## Not changed yet

- **Aiming rebuild:** the target is still picked from the robot's Y position, and the turret and calculator still use different hive coordinates.
- **Flywheel speed:** the table is not yet built from your measured points.
- **Turret in autonomous:** still off in every auto.
- **Turret aim:** hive coordinates are placeholders, there is no red/blue selection, the aim correction points are untuned, and the direction settings are not verified on the robot.
- **Turret rotation limits:** off. Turn them on if any wire rotates with the turret.
- **`CircuitAuto`** is not brought over from Meet-3.
- **Other README errors:** the Share button, the claim that autos drive the turret, and the list of test OpModes.

## Measuring RPM and turret angle at your shooting spots

**Plan:** stand in front of the red hive's up cell, facing it, with one side of the robot closer than the other. After the tip, repeat at the other end of the hive (the other cell is up). Use **3 spots per side** (close, middle, far), so 6 in total, plus 2 spare.

**Where you can stand:** the cell opens only on its outer end (along the hive's long axis, tilted about 30° up). Shoot from the end of the up cell, not from the hive's flank.

**Does it work?** Yes, inside the scoring zone.

- Send **RPM only**. Velocity is the same setting (ticks per second = RPM × 28 / 60).
- Keep **one P value** (now `0.031`). It controls how the motor holds speed and should not change with position. If the wheels overshoot or are slow to reach speed at some RPM, note it.
- **Turret angle is computed** from the pose and the hive geometry. Your hand-aimed readings check it.
- Speed between spots is worked out from the **distance to the opening**.
- It cannot cover the whole floor. Spots on the closed side of a cell, or too close, cannot score.
- Nothing is estimated beyond your nearest and farthest spots.

**The code is not ready for all these points yet.** `ShooterRPMTable` has only 5 slots. That is part of the aiming rebuild.

### What I need besides the sheet

1. **Field frame:** where (0, 0) is, which way X and Y point, what heading 0° means, and the robot's start pose.
2. **Hive:** the (x, y) of the center of each cell opening of the red hive, measured from the field walls.
3. **Robot:** where the turret's center of rotation is relative to the Pinpoint reference point (forward/left, inches), and where the ball leaves relative to the turret center.
4. **Confirm** that the turret reads 0° when pointing straight forward.

### 8 pollen tip the hive

A tip takes 8 pollen landing in the cell. With no misses that is two volleys of 4 at the same cell, with a 4-ball reload between them. Each miss adds shots.

- Pollen already in the cell may block or bounce out later balls, so the RPM window can narrow on balls 5–8. Record **each volley separately** (balls 1–4, 5–8, and a third volley if misses need one).
- The 8th ball that lands tips the hive. Misses do not count, so a third (or fourth) volley is sometimes needed. Count how many volleys it took. After each test (once it tips), tilt the hive back by hand (practice only) and empty the cell.
- Do not keep launching at the down cell while the hive is tipping (G417).
- `shootBalls()` opens the gate and feeds for `FEED_TIME_MS = 700 ms`. It is a timed feed, not a counted number of balls. Check on the robot that one press releases exactly 4.

### Before measuring

1. Check position tracking: push the robot to known tape marks and compare X, Y and heading.
2. Measure the center of each cell opening in the same X/Y coordinates.
3. Charge the battery and use POLLEN only. Note the battery voltage at each spot.

### How to measure one spot

1. In Panels, set `ShooterRPMTable.TUNING_MODE = true`. TeleOp then uses `TUNING_RPM` and `TUNING_KP` everywhere (RPM is limited to 1000–3000).
2. Park, hold still, and note X, Y and heading from the Driver Station.
3. Aim the turret by hand at the center of the opening and note `Turret measuredAngleDeg`.
4. Find the **lowest** and **highest** `TUNING_RPM` that score. The value to use is the middle.
5. At the middle RPM, shoot volley 1 (4 balls) and count the hits, reload 4, shoot volley 2 and count the hits. Repeat with a third volley if the hive has not tipped, and note how many volleys it took.
6. Reset the hive and empty the cell.
7. When finished, set `TUNING_MODE = false`.

### Data sheet

| Spot | X | Y | Heading (deg) | Up cell | Lowest RPM | Highest RPM | Turret angle (deg) | Hits volley 1 (of 4) | Hits volley 2 (of 4) | Hits volley 3 (of 4, if needed) | Volleys to tip | Battery (V) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A1 (close) | | | | | | | | | | | | |
| A2 (middle) | | | | | | | | | | | | |
| A3 (far) | | | | | | | | | | | | |
| B1 (close) | | | | | | | | | | | | |
| B2 (middle) | | | | | | | | | | | | |
| B3 (far) | | | | | | | | | | | | |
| Spare 1 | | | | | | | | | | | | |
| Spare 2 | | | | | | | | | | | | |

Side A is the first up cell (red's audience side). Side B is the other cell after the tip. Use the spares for a spot at the same distance as another one but at a different angle, to check that one speed works for both.

## Step 2: measured flywheel speeds (2026-12-12)

The app builds and the speed table was checked on a PC against all six measured rows. **Not run on the robot.**

| Spot | X, Y (heading 90) | Scored from | RPM now used |
|---|---|---|---|
| A | 58, 15 | 1920-1925 | 1922 |
| B | 34, 14 | 1800-1880 and 1790-1825 | 1815 |
| C | 15, 12 | 1790-1858 | 1824 |
| D | 83, 12 | 1845-1880 | 1862 |
| E | 128, 15 | 1886-1895 | 1890 |

- `ShooterRPMTable` now draws straight lines between tuned spots. The old curve missed the measured range at spots A, B and D (up to 40 RPM). It has 3 spare points.
- Flywheel P value is 0.02, as measured (was 0.031).
- "At speed" now means within 50 RPM (was 100).
- Shot-spot buttons use the table. Their 2170 placeholders are now 0 (= no override).
- Fallback `TARGET_RPM` is 1850 (was 2170).
- The autos use the table, so their shot speed changes too.
- `Auto_2_Tip_H` now saves its pose for TeleOp.

### Test on the robot

- [ ] At spot A, then C, then E: the screen shows the RPM above and `atSpeed=true`. If `atSpeed` stays false, R1 fires only after 3 s.
- [ ] Shoot one volley at each of the five spots.
- [ ] Turn the robot 180 degrees at spot A: X and Y should stay the same, and the turret should read about -170 instead of 8.
- [ ] Side B (the other cell) has not been measured.

## Turret shaking (2026-12-12)

Drivers saw the turret hunt left and right by a small angle. `ANGLE_TOLERANCE_DEGREES` 0.75 -> 1.5 and `ANGLE_EXIT_TOLERANCE_DEGREES` 1.5 -> 3.5. **Not run on the robot.** If it still shakes, try 2.5 and 4.5 in Panels (RobotConstants > Turret).

## Hive positions (2026-12-13)

Both turret targets now come from the TU13 manual: (59.25, 53) below Y 72 (`BOTTOM`) and (59.25, 91) above it (`TOP`). X is solid; Y is estimated from the CELL dimensions. Against the measured turret angles this is within 5 degrees. It aims about 10 degrees right of the earlier (52, 53) at spot A. **Not run on the robot.**

## Turret on in autonomous (2026-12-13)

`MainAuto`, `SecondAuto` and `TestAuto` now aim the turret and wait up to 750 ms for it before each shot. `Auto_2_Tip_H` does not shoot and is unchanged. **Not run on the robot.**

## Flywheels on for the whole 2-tip auto (2026-12-14)

`TestAuto` (`2_Tip_Auto`) now runs the flywheels from Play until it ends, at the table speed for the robot position, instead of spinning up from zero for each volley. The other autos are unchanged. **Not run on the robot.**

## Top shooting spot moved (2026-12-14)

TeleOp Circle (`OPPOSE_POSE`) and `2_Tip_Auto` `POINT3`: (60, 146) -> (65, 147). **Not run on the robot.**

## Y pod offset sign, and positions moved to match (2026-12-14)

`yPodOffset` 4.32 -> -3.8. This rests on the readings in "Robots Measurements.xlsx" (Y read about 16 in higher at heading 270 than at 90) and **has not been verified on the robot**. Test first: turn 180 degrees in place in TeleOp; X and Y should stay within 1-2 in.

Positions tuned under the old offset were moved so the robot goes to the same physical places:

| Value | Old | New |
|---|---|---|
| TeleOp Circle `OPPOSE_POSE` | 65, 147 | 65, 131 |
| TeleOp D-pad Left `TOP_ANGLE_SHOOT` | 29.5, 144.1 | 32, 128 |
| TeleOp D-pad Right `BOTTOM_ANGLE_SHOOT` | 25.4, 17.3 | 30, 16 |
| `POINT3` | 65, 147 | 65, 131 |
| `POINT3` controls | 37, 122 / 35, 115 | 30, 110 / 31, 100 |
| `POINT4` | 45, 57 | 37, 49 |
| `POINT4` controls | 43, 115 / 31, 122 | 39, 100 / 24, 110 |
| `POINT5` | 26, 57 | 18, 49 |
| `PARK` | 17, 110 | 17, 94 |

`POINT1`, `POINT2` and `SecondAuto` were not moved. To undo: set the offset back and restore the old values.

## One file for shooting values (2026-12-14)

`ShooterSettings.java` now holds every RPM and P value. `ShooterRPMTable`, `OuttakeControllerConfig` and `RobotConstants` start from it, so Panels looks as before. No value changed.

## Turret angles for spots A to E (2026-12-16)

`ShooterSettings.java` now has a `TURRET` value for each measured spot, taken from the "Turret angle" column of the measurement sheet (bottom side, heading 90): A 92, B 63, C 46, D 120, E 153. It is a field direction in degrees (turret angle plus robot heading). `NOT_MEASURED` means no value.

`TurretAngleTable` adds these spots to its own 3 points per half. For each spot the correction is the sheet direction minus the heading, minus the angle the code calculates there (about +4, +3, 0, +2, +5 degrees). Between spots the corrections are blended, nearer spots counting more; a spot is used only for its own half of the field (Y of 72 or more = top). The top half has no measured spots yet, so it uses the calculated angle only. **Not run on the robot.**

To switch it off: set `TurretAngleTable.ENABLED` to false, or set the `TURRET` values to `NOT_MEASURED`.

## Start position 8.5, 8 (2026-12-16)

TeleOp default start (`Field.START_POSE`), `2_Tip_Auto` (`TestAutoPoints.START_X`), `Auto_Bottom` (`MainAuto`) and `Auto_2_Tip_H` start at X 8.5, Y 8, heading 90 (was 56, 8, 90). `SecondAuto` (top side, 45, 148, 270) was not changed.

`2_Tip_Auto`: the line to `POINT1` started at `start` although the robot is at the shooting spot by then. With the start 50 in away that would have sent the robot back to the start first, so it now starts at the shooting spot. **Not run on the robot.**

## Bottom turret values also on the top half (2026-12-16)

The field is a mirror image across Y = 72 (hive targets 59.25, 53 and 59.25, 91), so `TurretAngleTable` now also uses the measured bottom spots A to E on the top half, at the mirrored place (same X, Y = 144 - Y, heading mirrored, e.g. A: 58, 129, 270). Each gets the same correction in turret degrees as its bottom spot (about +4, +3, 0, +2, +5). `TurretAngleTable.TOP_MIRROR_SIGN` (Panels, live) sets it: 1 = same correction, -1 = opposite sign, 0 = off. RPM needed no change: it depends only on the distance to the hive, which is the same at mirrored spots. **Top side not run on the robot.** If the top misses to one side by about the correction, try -1.

## Start position 57, 8 (2026-12-16)

The start is now X 57, Y 8, heading 90 (was 8.5, 8) in TeleOp `Field.START_POSE`, `2_Tip_Auto` `TestAutoPoints.START_X`, `MainAuto` and `Auto_2_Tip_H`. `SecondAuto` is unchanged.

## Start position 56, 8 (2026-12-16)

The start is X 56, Y 8, heading 90 again (was 57, 8) in TeleOp `Field.START_POSE`, `2_Tip_Auto` `TestAutoPoints.START_X`, `MainAuto` and `Auto_2_Tip_H`. `SecondAuto` is unchanged.

## Turret starts at 90 degrees (2026-12-16)

At Play the turret now turns to 90 degrees (left of straight ahead) and holds there, instead of tracking the hive straight away. It starts tracking at the first shot. In `MainAuto` (`Auto_Bottom`), `2_Tip_Auto` and `SecondAuto` the hold ends when `shootBalls()` starts. In TeleOp it applies only when TeleOp is started on its own (straight after an autonomous the turret keeps tracking), and ends at the first R1 shot, or Gamepad 2 Dpad Down (track) / Dpad Up (home angle). New live values in `RobotConstants.Turret`: `START_ANGLE_DEGREES` (90) and `HOLD_START_ANGLE` (true; false = track from Play as before). The turret must still point straight forward at Init, because the zero is taken there. **Not run on the robot.**

## Solo TeleOp: one controller for testing (2026-12-17)

New OpMode **Solo TeleOp** (TeleOp group): Main TeleOp's robot code with driving and the mechanisms on one controller, for testing with one person. FTC has no third gamepad, so `SoloGamepad.java` turns the one controller (paired as gamepad 1) into a made-up gamepad 1 and gamepad 2 every loop.

Buttons (Xbox letters in brackets): the sticks drive and turn. As on gamepad 1, Dpad Up / Down change the speed, Dpad Left / Right drive to the top / bottom angle shot and Share resets the pose. Triangle (Y) drives to the top spot (`OPPOSE_POSE`) and Circle (B) to the bottom shooting spot (`BOTTOM_SHOOT`). Cross (A) = intake, Square (X) or L2 = transfer, R2 = shoot balls, L1 = outtake (the intake backwards), R1 = slow mode. The Main TeleOp jobs with no button in that list (align, flower servo, twitch, reverse transfer, gate, the four turret buttons) are on the touchpad held down + the button they have in Main TeleOp. A Cross or Circle press that starts while Options is held is ignored, so pairing a controller cannot run the intake or start a drive. The full table is in `README.md`.

Main TeleOp behaves as before. It now reads its buttons through `driverPad` / `operatorPad`, which are the real gamepad 1 and gamepad 2 there. A new button in `MainTeleOp` must also be added to `SoloGamepad`.

The app builds, and the button mapping was checked on a PC with a fake controller. **Not run on the robot.** The touchpad jobs need the Driver Station to pass on the DualSense touchpad button, which is not confirmed: on the Solo TeleOp init screen the `Touchpad` line must change to `HELD` while it is pressed down. If it does not, change the one line in `SoloGamepad.shiftHeld()`.

## Turret start hold off by default, global angle on the init screen (2026-12-17)

The 90 degree start was meant as a FIELD angle: with the robot facing the hive (heading 90) a turret pointing straight ahead already reads 90 on `TURRET GLOBAL ANGLE`. The earlier start hold turned the turret 90 degrees LEFT of the robot (field angle 180), so `Turret.HOLD_START_ANGLE` is now false (the turret tracks the hive from Play; the hold code stays and can be switched on in Panels). TeleOp's init screen also shows `Turret GLOBAL angle (live)` (turret angle + start heading). **Not run on the robot.**

## Turret directions read from ShooterSettings again (2026-12-17)

`TurretAngleTable` reads the turret directions of spots A to H (`A_TURRET` to `H_TURRET`) straight from `ShooterSettings.java` again, and the `POINTn_TURRET_DEG` values added to `ShooterRPMTable` in the previous commit are removed. They are not in Panels: change them in `ShooterSettings.java`. **Not run on the robot.**

## 2_TIP_TURRET_AUTO: turret straight ahead for the point 3 shot (2026-12-19)

At point 3 (the TOP_ANGLE_SHOOT spot) `Auto2TipTurret` now turns the turret to 0 (straight ahead on the robot) as soon as it arrives, shoots, and then puts the turret back to tracking the hive. `shootBalls()` waits for the turret to reach 0 (at most `Turret.AIM_WAIT_TIMEOUT_MS`), the same way it waits for the turret to be on the hive at the other shots. The other shots are unchanged. With the turret at 0 this shot is aimed by the robot heading alone (`POINT3_HEADING_DEG`): while tracking, the turret pointed about 16 degrees left of straight ahead at this spot. The app builds, and the turret steps were checked on a PC against the real turret code with a made-up turret. **Not run on the robot.**

## Controllers buzz when the intake is full (2026-12-19)

In Main TeleOp and Solo TeleOp both controllers now buzz once when the intake is full (4 balls). The buzz for "turret aimed at the hive" is removed, so a buzz now only means full.

There is no ball sensor. With 4 balls on board the last one cannot move on, so the intake motor strains against it: it slows down and pulls more current. The new `IntakeFullDetector.java` watches the intake motor current, which the new `IntakeSubsystem.getIntakeCurrentAmps()` reads from the hub, and reports full when the current has stayed at or above `Intake.FULL_CURRENT_AMPS` (4.0) for `Intake.FULL_HOLD_MS` (300) without a break. The first `Intake.FULL_STARTUP_IGNORE_MS` (400) after the intake starts are ignored, because a motor pulls a burst of current while it gets up to speed. The current is only read while the intake is pulling in with the gate closed and no shot running, which adds a few milliseconds to those loops. It buzzes again only after the intake button was let go or the current dropped. `Intake.FULL_BUZZ_ENABLED` = false turns it off. All four values are live in Panels. The autonomous programs are not changed.

The Main TeleOp screen has two new lines, `Intake current` and `Intake full`, with the numbers needed to set the values. The steps are in `README.md` under **Intake-full buzz**.

**The three numbers are guesses, and nothing was run on the robot.** Whether the 4th ball raises the current enough to tell it apart from 3 balls is not known until it is measured. The app builds. The detector was checked on a PC with made-up currents (start-up burst, balls passing, a jam, noisy readings, stalled loops), and Main TeleOp's buzz code was run on a PC against a made-up intake motor, gate and controllers.

## Intake locks when it is full (2026-12-19)

In Main TeleOp and Solo TeleOp the intake button now does nothing from the moment the intake is full (4 balls, the same moment the controllers buzz). It works again when the shoot button is pressed, the gate is opened by hand, or the intake is reversed; then the intake runs until the detector reports full again. Transfer, reverse intake and the shoot sequence are never locked. The Main TeleOp screen has a new `Intake lock` line. `Intake.FULL_LOCK_ENABLED` = false (live in Panels) turns the lock off and keeps the buzz.

The lock uses the same detector as the buzz, so it is only as good as `Intake.FULL_CURRENT_AMPS`, which is still a guess: too low and the intake locks with fewer than 4 balls, too high and it never locks.

A new OpMode, **Test: Intake Full Tuner** (`IntakeFullTuner.java`, math in `IntakeFullTuning.java`), finds the three values. It runs the intake for 3 seconds with 0, 1, 2, 3 and 4 balls, records the current, and shows `FULL_CURRENT_AMPS` (halfway between the 3-ball and 4-ball current), `FULL_HOLD_MS` (longer than any ball took to pass) and `FULL_STARTUP_IGNORE_MS` (longer than the start-up burst), checked against every run with the real detector. If the 4th ball does not raise the current enough it says so. The steps are in `README.md` under **Intake-full buzz**. `IntakeFullDetector` got a second `update` that takes the three values as arguments, which the tuner uses; its behaviour in TeleOp is unchanged. The app builds, and the math and the OpMode were run on a PC with made-up currents. **Not run on the robot.**

This change also repairs `MainTeleOp.java` on `Leauge-Meet_Test`. The "changes made" commit had put back an older `MainTeleOp.java`, from before the three commits pulled from `Murali&Ravi` that day. It did not compile against their `RobotConstants`, `TurretAngleTable` and `TurretSubsystem`, and it had dropped the intake-full buzz. `MainTeleOp.java` is now their version plus the buzz and the lock.

## Intake counts balls instead of waiting for a high current (2026-12-19)

On the robot the old full check was unreliable: it locked at 2 balls, at 3, and sometimes let more than 4 in. It looked for one thing, the current staying above one fixed number (`FULL_CURRENT_AMPS`, 2.85 A) for `FULL_HOLD_MS` (150 ms). A ball squeezing through can stay above that for 150 ms (lock at 2 or 3), and a 4th ball that does not push the current that high never trips it (more than 4).

Main TeleOp and Solo TeleOp now COUNT the balls with the new `IntakeBallCounter.java`. It keeps track of the intake's normal current (which drifts as the motor warms up and as balls sit against the rollers) and counts one ball for every bump of at least `Intake.BALL_RISE_AMPS` (0.35 A) above it that lasts `BALL_MIN_MS` (40 ms). A bump within `BALL_GAP_MS` (200 ms) of the last one is the same ball. Because it compares with the intake's own current, a small bump still counts. At `FULL_BALL_COUNT` (4) both controllers buzz and the intake locks, as before. Backup: a bump lasting `BALL_STUCK_MS` (700 ms) means the last ball cannot move on, and counts as full even if a ball was missed.

- The count is kept when the intake button is let go, so balls picked up one press at a time add up. Before, every press started from nothing.
- It goes back to 0 when a shot starts or the gate is opened by hand. Reversing a locked intake unlocks it and sets the count to 3, so the next ball locks it again.
- Both controllers give a short buzz for every ball counted (`BALL_BUZZ_EACH`, set false once it is tuned).
- New screen lines: `Intake balls` (count), `Intake current` (current, normal current, the level that counts), `Intake bumps` (the last 6 bumps: height above normal and length, and the biggest rise that was not counted).
- `FULL_CURRENT_AMPS`, `FULL_HOLD_MS`, `FULL_STARTUP_IGNORE_MS` and `IntakeFullDetector` are no longer used by TeleOp. **Test: Intake Full Tuner** still works the old way and does not tune the new values.

**`BALL_RISE_AMPS` is a guess. Nothing was run on the robot.** The app builds. The counter was run on a PC against made-up currents: 4 balls in one press with bumps of 0.45 to 1.25 A and 90 to 290 ms (50 tries), one ball per press with the button let go in between (30 tries), no balls over 5 presses (30 tries, never counted), a double-peaked bump (counted once), a stuck 4th ball, reset and the reverse case. All passed. To tune, see `README.md` under **Intake-full buzz**.
