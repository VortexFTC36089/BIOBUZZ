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

## Turret aim on the other side (2026-12-12)

The side measured at Y 12-15 (`BOTTOM` in the code) aims well and is unchanged at (52, 53). The other side (`TOP`, robot Y above 72) was off. Its target moved from (60, 94) to (66.5, 91): the working point turned 180 degrees about the red hive center (59.25, 72) from the manual. At the turned spots the code now gives the same turret angle and RPM as your measured ones. **Not run on the robot.**

The manual puts both red cell openings at X 59.25, but the working side needs X 52. So something is off by about 7 in (about 9 degrees close up): turret zero, `ENCODER_TO_TURRET_RATIO` or position tracking. Worth checking.
