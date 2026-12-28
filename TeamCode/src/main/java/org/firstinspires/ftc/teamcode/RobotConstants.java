package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;


/**
 * Single place for hardware map names and non-Pedro tunable values.
 *
 * <p>OpModes and subsystems should read names and powers from here instead of
 * scattering magic strings and numbers. Pedro Pathing still owns its own
 * drivetrain/localizer/algorithm constants; those live in
 * {@code pedroPathing.Constants} once the localizer is chosen.
 *
 * <p>Hardware this file currently assumes:
 * <ul>
 *    <li>Four mecanum drive motors: {@code left_front}, {@code right_front},
 *       {@code left_back}, {@code right_back}</li>
 *    <li>One intake {@link com.qualcomm.robotcore.hardware.DcMotor}: {@code intake}</li>
 *    <li>One transfer {@link com.qualcomm.robotcore.hardware.DcMotor}: {@code transfer}</li>
 *    <li>Two outtake {@link com.qualcomm.robotcore.hardware.DcMotor}s:
 *       {@code outtake_left}, {@code outtake_right}</li>
 *    <li>Two turret {@link com.qualcomm.robotcore.hardware.CRServo}s:
 *       {@code turretServoLeft}, {@code turretServoRight}, plus a REV Through Bore
 *       Encoder V2 plugged into the encoder socket of the motor port named by
 *       {@code Turret.ENCODER_PORT} (all eight motor ports are in use, so it has no
 *       config name of its own)</li>
 *    <li>One two-position {@link com.qualcomm.robotcore.hardware.Servo}: {@code flower}</li>
 *    <li>goBILDA Pinpoint localizer named {@code pinpoint}</li>
 * </ul>
 */
public final class RobotConstants {

    /**
     * Prevents anyone from accidentally constructing this holder class.
     */
    private RobotConstants() {
        // Utility class: constants only.
    }

    /**
     * Driver Station groups used on {@code @TeleOp} / {@code @Autonomous}
     * annotations so the OpMode list stays organized.
     */
    public static final class OpModeGroups {
        public static final String TELEOP = "TeleOp";
        public static final String AUTO = "Auto";
        public static final String TEST = "Test";
        public static final String SAMPLES = "Samples";
        public static final String PEDRO = "Pedro";
    }

    /**
     * Driver Station names of the match OpModes, and which TeleOp follows autonomous.
     *
     * <p>Every OpMode name must be different. If two OpModes share a name the SDK renames
     * both, and one of them stops being listed as Autonomous and loses its preselected
     * TeleOp.
     */
    public static final class OpModeNames {
        /** Name of {@link MainTeleOp} on the Driver Station. */
        public static final String MAIN_TELEOP = "Main TeleOp";

        /** Name of {@link SoloTeleOp}: Main TeleOp with both gamepads' jobs on one controller. */
        public static final String SOLO_TELEOP = "Solo TeleOp";

        /** Name of {@link ShooterTuningTeleOp}: a button for every point of the shooter table. */
        public static final String SHOOTER_TUNING_TELEOP = "Shooter Table Tuning";

        /**
         * The TeleOp the Driver Station switches to by itself when an autonomous ends.
         * CHANGE THIS ONE LINE to send both autonomous programs to a different TeleOp.
         * It must be exactly the {@code name} of an OpMode annotated {@code @TeleOp}
         * (for example {@code "Test: Intake"}); if it matches nothing, no TeleOp is
         * preselected.
         *
         * <p>The Driver Station selects that TeleOp for you. A driver still has to press
         * Init and then Play: the Robot Controller only starts an OpMode when the Driver
         * Station tells it to, so code cannot start TeleOp. Check the switch once on your
         * own Driver Station: run an autonomous, let it end, and confirm this TeleOp is
         * the one selected.
         */
        public static final String TELEOP_AFTER_AUTO = MAIN_TELEOP;

        /** {@link MainAuto}: starts at the bottom of the field, (56, 8) facing 90 degrees. */
        public static final String AUTO_BOTTOM = "AutoPath Bottom";

        /** {@link SecondAuto}: starts at the top of the field, (56, 136) facing 270 degrees. */
        public static final String AUTO_TOP = "AutoPath Top";
    }

    /**
     * Hardware map names and TeleOp drive helpers for the mecanum chassis.
     *
     * <p>These strings must match the Robot Controller configuration exactly.
     * Motor directions are intentionally not stored here; Pedro's drivetrain
     * config owns direction because the follower is what commands the wheels.
     */
    @Configurable
    public static final class Drive {
        public static final String FRONT_LEFT = "left_front";
        public static final String FRONT_RIGHT = "right_front";
        public static final String BACK_LEFT = "left_back";
        public static final String BACK_RIGHT = "right_back";

        /**
         * Starting speed multiplier and step size when adjusting drive speed
         * with D-pad Up / D-pad Down.
         */
        public static double DEFAULT_SPEED_MULTIPLIER = 1.00;
        public static double SPEED_STEP = 0.10;
        public static double MIN_SPEED_MULTIPLIER = 0.20;
        public static double MAX_SPEED_MULTIPLIER = 1.00;

        /**
         * Stick magnitude that counts as "the driver is moving" when we cancel
         * an automated drive-to-pose.
         *
         * <p>A small deadzone avoids cancelling because of stick drift.
         */
        public static double AUTOMATION_CANCEL_DEADZONE = 0.15;
    }

    /**
     * goBILDA Pinpoint odometry computer.
     *
     * <p>Pedro docs: plug the Pinpoint into an I2C port other than 0 (port 0
     * is the Control Hub IMU), sticker/ports facing up, forward pod in the
     * Pinpoint X port and strafe pod in the Y port.
     */
    public static final class Localizer {
        public static final String PINPOINT = "pinpoint";
    }

    /**
     * Hardware map names and power values for the intake and transfer motors.
     *
     * <p>Powers are unitless motor commands in {@code [-1.0, 1.0]}. Positive
     * vs negative is a hardware convention; we treat positive as "intake"
     * until the team verifies the motor wiring.
     */
    @Configurable
    public static final class Intake {
        public static final String MOTOR = "intake";
        public static final String TRANSFER_MOTOR = "transfer";

        /**
         * Encoder ticks per output revolution for the transfer motor.
         */
        // TODO(team): set for the real transfer motor / gearbox
        public static double TRANSFER_TICKS_PER_REV = 28.0;

        /**
         * Target velocity in RPM for the transfer motor when using encoder velocity control.
         */
        // TODO(team): tune transfer target RPM on the robot
        public static double TRANSFER_TARGET_RPM = 1550;

        /**
         * Velocity PIDF coefficients applied to the transfer motor in
         * {@code RUN_USING_ENCODER} mode via {@code DcMotorEx.setVelocityPIDFCoefficients()}.
         */
        // TODO(team): tune transfer velocity PIDF gains on the robot
        public static double TRANSFER_KP = 40.0;
        public static double TRANSFER_KI = 0.0;
        public static double TRANSFER_KD = 0.5;
        public static double TRANSFER_KF = 10.0;

        /**
         * Power used on the intake motor while pulling game elements in.
         */
        // TODO(team): tune so pieces ingest without jamming
        public static double INTAKE_POWER = 1;

        /**
         * Power used on the intake motor while reversing / outtaking.
         * Negative of intake by default so one sign convention is easy to flip later.
         */
        // TODO(team): tune so pieces eject cleanly
        public static double OUTTAKE_POWER = -0.80;

        /**
         * Power used on the transfer motor while pulling game elements in
         * with the intake.
         */
        // TODO(team): tune transfer intake speed on the robot
        public static double TRANSFER_INTAKE_POWER = 1;

        /**
         * Power used on the transfer motor while reversing / ejecting.
         */
        // TODO(team): tune transfer reverse speed on the robot
        public static double TRANSFER_REVERSE_POWER = -.8;

        /**
         * How far a trigger must be pressed before we treat it as held.
         *
         * <p>Triggers rest slightly above 0.0 on many gamepads, so a deadzone
         * prevents the intake from twitching when nobody is pressing.
         */
        public static double TRIGGER_DEADZONE = 0.15;

        /**
         * Intake-full buzz in Main TeleOp. While the intake is pulling in against the closed
         * gate, TeleOp reads the intake motor current every loop. When it stays at or above
         * {@link #FULL_CURRENT_AMPS} for {@link #FULL_HOLD_MS} (4 balls: the last one cannot
         * move on), it buzzes both controllers once. See {@link IntakeFullDetector}.
         *
         * <p>False turns the buzz off. The current is then not read at all (the read takes a
         * few milliseconds of every loop while the intake runs).
         */
        public static boolean FULL_BUZZ_ENABLED = true;

        /**
         * Intake lock in Main TeleOp and Solo TeleOp. True: from the moment the intake
         * counts as full (the same moment the controllers buzz), the intake button does
         * nothing, so a 5th ball cannot be picked up. The button works again when the balls
         * start leaving: the shoot button is pressed, the gate is opened by hand, or the
         * intake is reversed.
         *
         * <p>False: the controllers still buzz, and the intake button always works. Set it
         * to false if the intake locks with fewer than 4 balls on board and
         * {@link #FULL_HOLD_MS} cannot be fixed in time. It has no effect while
         * {@link #FULL_BUZZ_ENABLED} is false, because then nothing tells when the intake is
         * full.
         */
        public static boolean FULL_LOCK_ENABLED = true;

        // ---- Ball counting (used by Main TeleOp and Solo TeleOp, see IntakeBallCounter) ----
        // Every ball going in makes a short bump in the intake motor current. Each bump of
        // at least BALL_RISE_AMPS above the intake's normal current counts as one ball.
        // The count is kept when the intake is let go and goes back to 0 when you shoot.
        // The Driver Station shows "Intake balls" and "Intake bumps" to tune these.

        /** The robot is full, and the intake locks, at this many balls. */
        public static int FULL_BALL_COUNT = 4;

        /**
         * How far (amps) the current must rise above the intake's normal current to count a
         * ball. LOWER = more sensitive. Feed balls one at a time and watch "Intake bumps":
         * set this to about half of the smallest bump a real ball makes.
         * Count too LOW (a ball went in, no count): lower this.
         * Count too HIGH (counts with no ball, or 2 for one ball): raise this, or raise
         * {@link #BALL_GAP_MS}.
         */
        // TODO(team): a guess. Tune on the robot (see above).
        public static double BALL_RISE_AMPS = 0.35;

        /** A bump must last this long (ms) to count. Filters out single noisy readings. */
        public static double BALL_MIN_MS = 40;

        /**
         * After a bump ends, a new bump within this time (ms) is the same ball, not a new
         * one. Raise it if one ball counts twice; lower it if two balls close together
         * count as one.
         */
        public static double BALL_GAP_MS = 200;

        /**
         * A bump that lasts this long (ms) means the last ball cannot move on: the robot
         * counts as full even if the count is lower (a ball was missed). Raise it if the
         * intake locks while a ball is only slow to go through.
         */
        public static double BALL_STUCK_MS = 700;

        /** The current is ignored this long (ms) after the intake starts (start-up burst). */
        public static double BALL_STARTUP_IGNORE_MS = 300;

        /** True: both controllers get a short buzz for every ball counted (handy while tuning). */
        public static boolean BALL_BUZZ_EACH = true;

        /**
         * Intake motor current, in amps, that counts as "full". It belongs between the
         * current with 3 balls on board and the current with 4.
         *
         * <p>Measure both in Main TeleOp, where the Driver Station shows
         * {@code Intake current}. Hold the intake button and feed balls one at a time:
         * <ol>
         *    <li>With 3 balls in, read the current while the intake keeps running.</li>
         *    <li>Feed the 4th ball, keep holding, and read the current again. It must be
         *        clearly higher and stay there.</li>
         *    <li>Set this value about halfway between the two numbers.</li>
         * </ol>
         * If the 4th ball does not raise the current, the motor cannot tell that the intake
         * is full and this buzz cannot work: set {@link #FULL_BUZZ_ENABLED} to false.
         */
        // USED by Main TeleOp (IntakeFullDetector) for the buzz and the lock. The BALL_* values
        // above are NOT used: nothing runs IntakeBallCounter.
        // Measured 2026-12-21 with "Test: Intake Full Tuner", 3 rounds: 3 or fewer balls
        // settle at up to 1.60 A, 4 balls at 3.45 A or more. 2.55 A is halfway.
        public static double FULL_CURRENT_AMPS = 2.55;

        /**
         * How long, in milliseconds, the current must stay at or above
         * {@link #FULL_CURRENT_AMPS} without a break before the intake counts as full. A ball
         * squeezing through the intake also raises the current, but only for a moment; this
         * time is what tells the two apart.
         *
         * <p>Raise it if the controllers buzz while a ball is only passing through: the
         * {@code Intake full} line shows the longest time the current stayed up, so set this
         * above the time it shows when a ball passes. Lower it if the buzz comes too late.
         */
        // The tuner asked for 150 (a placed ball never reached the level). 300 leaves room for
        // a ball hitting the intake hard or two coming in together in a match. Lower it back
        // toward 150 if the buzz comes too late; raise it if it still locks early.
        public static double FULL_HOLD_MS = 300;

        /**
         * The current is ignored for this long, in milliseconds, after the intake starts
         * pulling in. A motor pulls a burst of current while it gets up to speed, and that
         * burst must not count as a full intake.
         */
        // Measured with the tuner: start-up burst up to 473 ms; the largest of the 3 results.
        public static double FULL_STARTUP_IGNORE_MS = 850;

        /**
         * True: the intake current is scaled to {@link #FULL_REFERENCE_VOLTS} before it is
         * compared with {@link #FULL_CURRENT_AMPS}, so the full level works the same on a
         * fresh or a tired battery (a straining motor pulls less current at lower voltage).
         * The Intake Full Tuner shows the scaled current too.
         */
        public static boolean FULL_VOLTAGE_COMPENSATION = true;

        /**
         * Battery voltage the FULL_ values are measured at, in volts. The tuning on
         * 2026-12-21 was done at about 12.9 V (12.87 to 13.03 V on the Driver Station).
         * Re-tuning with the tuner gives values for this voltage automatically.
         */
        public static double FULL_REFERENCE_VOLTS = 12.9;
    }

    /**
     * Hardware map names and flywheel RPM settings for the dual-motor outtake
     * mechanism.
     *
     * <p>Both outtake motors use custom voltage feedforward and proportional
     * velocity feedback to hold a target RPM.
     */
    @Configurable
    public static final class Outtake {
        public static final String LEFT_MOTOR = "outtake_left";
        public static final String RIGHT_MOTOR = "outtake_right";

        /**
         * Encoder ticks per flywheel revolution. 28 is the current assumption
         * for a bare goBILDA motor with no external reduction; verify it against
         * the exact motor's encoder specification before relying on RPM values.
         */
        // TODO(team): verify the SDK encoder ticks per revolution for the exact motor
        public static double TICKS_PER_REV = 28.0;

        /**
         * Fixed flywheel RPM used whenever the outtake is spun up.
         */
        // TODO(team): tune so pieces score cleanly
        public static double TARGET_RPM = ShooterSettings.BACKUP_RPM;
        /** Alternate target used by the outtake tuning OpMode; tune for the second shot mode. */
        public static double SECONDARY_TARGET_RPM = ShooterSettings.SECOND_TUNING_RPM;
        /**
         * How close actual RPM must be to target to count as at speed.
         */
        // Some spots only score within a few dozen RPM. Do not go below about 45: the hub
        // measures a 28-tick motor in steps of about 43 RPM.
        public static double RPM_TOLERANCE = ShooterSettings.RPM_TOLERANCE;

        /**
         * True makes Main TeleOp take the flywheel RPM from {@link ShooterCalculator}
         * (projectile physics) instead of the measured {@link ShooterRPMTable}.
         * The Kp is then fixed at {@link #SHOOTER_CALCULATOR_KP}. Shot spots do not change the flywheels while
         * this is true (the drive-to-pose buttons still drive there);
         * {@code ShooterRPMTable.TUNING_MODE} still overrides everything.
         */
        // Off until the calculator is checked against measured shots, so TeleOp and
        // autonomous both use ShooterRPMTable.
        public static boolean USE_SHOOTER_CALCULATOR = false;
        /**
         * Kp (volts per RPM of error, both wheels) used at every distance while the
         * calculator sets the RPM. 0 uses the Kp values in {@link OuttakeControllerConfig}.
         */
        public static double SHOOTER_CALCULATOR_KP = 0.0265;
        /** Flywheel diameter in inches, used by {@link ShooterCalculator}. */
        public static double FLYWHEEL_DIAMETER_INCHES = 2.834645669;
        /**
         * Fraction of the calculated wheel speed that actually reaches the POLLEN, used by
         * {@link ShooterCalculator}. Lower it if shots fall short, raise it if they go long.
         */
        // TODO(team): placeholder; tune on the robot
        public static double SHOT_EFFICIENCY = 1.0;

        /**
         * Gate servo that holds game pieces back from the flywheels. It is
         * opened manually (Gamepad 2 L2 in TeleOp) and is closed
         * otherwise.
         */
        public static final String GATE_SERVO = "outtake_gate";
        // TODO(team): set both gate positions on the robot (0.0 to 1.0)
        public static double GATE_CLOSED_POSITION = .6;
        public static double GATE_OPEN_POSITION = .72;
    }


    /**
     * goBILDA Gear-Driven Turret (2.75:1 Ratio, 105mm ID) driven by TWO continuous-rotation
     * servos and measured by a REV Through Bore Encoder V2 geared to the turret ring (on
     * its own small gear, see {@link #ENCODER_TO_TURRET_RATIO}). Both servos sit on the
     * same side of the turret and their pinions mesh with the same turret gear. The turret
     * angle is read from the encoder, so it does not drift.
     *
     * <p>Tunable from Panels. This class is {@code @Configurable} and every tunable value is
     * a plain (non-final) static field that {@link TurretSubsystem} reads again on every
     * loop, so a number edited in Panels takes effect right away, even while an OpMode runs.
     * Panels edits are NOT saved to this file and are lost when the Robot Controller app
     * restarts: when a value is right, copy it here. Hardware names, the encoder port and the
     * physical constants ({@link #GEAR_RATIO}, {@link #SERVO_FREE_SPEED_RPM}, ...) stay
     * {@code final}. Change a direction flag (ENCODER_REVERSED, SERVO_*_REVERSED) only while
     * the turret is stopped.
     */
    @Configurable
    public static final class Turret {
        // Hardware map names (must match the Robot Controller config exactly).
        public static final String SERVO_LEFT = "turretServoLeft";
        public static final String SERVO_RIGHT = "turretServoRight";

        /**
         * Config name of the MOTOR whose encoder socket the REV Through Bore Encoder V2
         * is plugged into.
         *
         * <p>The robot already uses all eight motor ports (four drive, intake, transfer,
         * two outtake), so the turret encoder cannot have a port or a config name of its
         * own. Its 4-pin quadrature cable goes into the ENCODER socket next to a motor that
         * does not use its own encoder, and the code reads the count through that motor.
         * The drive motors and the intake motor qualify (they run without their encoders).
         * Do NOT use the transfer or outtake ports (they run on their encoders).
         * REV recommends hub motor ports 0 or 3 for this high-resolution encoder.
         *
         * <p>This name MUST be the motor whose encoder socket the cable is really in. If it
         * is not, the measured turret angle never changes and the turret cannot aim. The
         * turret code only reads the count; it never changes that motor's mode, power or
         * direction.
         */
        // Changed from Intake.MOTOR on 2026-11-20. The turret spun slow circles in TRACKING
        // because the count read through the intake port never changed, so the measured
        // angle was stuck at 0. Branch today_working-one had already moved this to the
        // front-right drive port on 2026-11-16 (commit 4742a74); this branch never got that
        // change. CONFIRM IT on the Main TeleOp init screen: turn the turret by hand, the
        // screen lists every motor port whose encoder count is changing. The port it lists
        // is the name that belongs here. (Pedro does not use the drive motor encoders; the
        // robot is localized by the Pinpoint.)
        public static final String ENCODER_PORT = Drive.FRONT_RIGHT;

        /** Quadrature counts per revolution of the REV Through Bore Encoder V2 (2048 CPR x 4). */
        public static final double ENCODER_TICKS_PER_REV = 8192.0;

        /** Servo turns per one turret turn, fixed by the 2.75:1 gear-driven turret. */
        public static final double GEAR_RATIO = 2.75;

        /**
         * Turret turns per ONE encoder turn. {@code 1 / GEAR_RATIO} is only right if the
         * encoder turns exactly as often as a servo pinion (it rides on a servo shaft, or on
         * its own gear with the SAME tooth count as the servo pinion). With the encoder on
         * its own gear on the turret ring, this is
         * {@code encoder gear teeth / turret ring teeth}.
         *
         * <p>Measure it instead of trusting it: press Init on Main TeleOp with the turret
         * straight forward, turn it exactly ONE full turn by hand and read
         * {@code ticks since zero}. Then set this to {@code 8192.0 / that number}. The
         * value below is 22582.4 ticks per turn ({@code 1 / GEAR_RATIO} would be 22528).
         * A wrong value does not make the turret spin; it makes it aim off by a constant
         * factor.
         */
        // TODO(team): measure on the robot (see above)
        public static double ENCODER_TO_TURRET_RATIO = ENCODER_TICKS_PER_REV / 22582.4;

        /**
         * Set true if turning the turret counterclockwise (looking down from above, the
         * +angle direction) makes {@code Turret measuredAngleDeg} go DOWN. A pinion on a
         * ring gear spins opposite to the ring, so this often needs to be true.
         *
         * <p>Check it in INIT of Main TeleOp, before Play: the turret servos are unpowered
         * there and the init screen shows the live angle and ticks, so turn the turret by
         * hand and watch. The sign also depends on the motor TYPE chosen for the shared
         * port in the Robot Controller config (some types, such as goBILDA 5202 and REV HD
         * Hex, are counted in reverse), so re-check this flag after changing the type or
         * {@link #ENCODER_PORT}. The shared motor's own FORWARD/REVERSE setting does not
         * matter: TurretSubsystem cancels it out.
         */
        // Set true on 2026-11-18 as a guess (the encoder was not being read that day, see
        // ENCODER_PORT). NOT YET VERIFIED. Verify on the init screen: turret turned LEFT by
        // hand -> measuredAngleDeg must go UP. If it goes DOWN, set this to false.
        // TODO(team): verify on the robot
        public static boolean ENCODER_REVERSED = true;

        /**
         * Flip so BOTH servos push the turret the same direction, and so positive power
         * turns the turret counterclockwise (+angle). Test each servo alone at low power
         * first; if they fight each other they can burn out.
         *
         * <p>Both servos are mounted facing the same way on the same side of the turret,
         * and both pinions mesh with the same turret gear, so they must spin the same
         * way to move it. The two flags must therefore always MATCH (both false or both
         * true). If the turret turns away from the target instead of toward it, flip
         * BOTH flags together, never just one.
         */
        // Set true on 2026-11-18 together with ENCODER_REVERSED (see above). NOTE: on that
        // day the encoder was not being read (see ENCODER_PORT), so ENCODER_REVERSED was a
        // guess and still has to be checked by hand on the init screen. If the servo and
        // encoder directions disagree the turret cannot run away: TurretSubsystem notices
        // the encoder moving against the commanded power, flips the servo direction at run
        // time and shows "SERVO DIRECTION AUTO-FLIPPED" on the Driver Station with the
        // steps to find out which flag is the wrong one.
        public static boolean SERVO_LEFT_REVERSED = true;
        public static boolean SERVO_RIGHT_REVERSED = true;

        /**
         * Servo power used while the operator jogs the turret by hand with Gamepad 2
         * Dpad Left / Right. Also the quickest direction check: Dpad LEFT must turn the
         * turret LEFT (counterclockwise from above) and make measuredAngleDeg go UP.
         * Keep it above SERVO_DEADBAND_POWER (0.085) or the turret will not move.
         */
        public static double JOG_POWER = 0.18;

        /**
         * Direction monitor: a commanded power at or above this (either sign) is expected
         * to move the turret THAT way. If instead the encoder moves the other way by
         * {@link #RUNAWAY_DEGREES}, the servo and encoder directions disagree and the
         * subsystem flips the servo direction at run time (see {@link #SERVO_LEFT_REVERSED}).
         */
        public static double DIRECTION_MONITOR_MIN_POWER = 0.30;

        /** See {@link #DIRECTION_MONITOR_MIN_POWER}. Big enough that a hand bump cannot trigger it. */
        public static double RUNAWAY_DEGREES = 10.0;

        /**
         * Coast allowance for the direction monitor, in seconds. After a fast move the
         * turret coasts past the target while the command has already reversed. That is
         * normal, not a reversed servo, so on top of {@link #RUNAWAY_DEGREES} the turret may
         * travel against a new command by (its speed when the command reversed) x (this
         * time) before the monitor reacts. Without it, a heavy turret's overshoot causes a
         * false flip, and a false flip makes the turret run away for real. Raise this if
         * "SERVO DIRECTION AUTO-FLIPPED" shows up on a turret whose directions are right.
         */
        public static double DIRECTION_MONITOR_COAST_SECONDS = 0.3;

        /**
         * Direction monitor, second test. With reversed directions and the target behind
         * the turret, the turret does not run away: it gets pushed to the point exactly
         * OPPOSITE the target and buzzes there, the command reversing every loop or two.
         * A correct turret never reverses its command while it is more than 90 degrees
         * from the target (it only does that once, when the target passes directly
         * behind). This many reversals in {@link #ANTIPODE_CHATTER_SECONDS}, all more than
         * 90 degrees from the target, are treated as reversed directions.
         */
        public static int ANTIPODE_CHATTER_REVERSALS = 4;

        /** See {@link #ANTIPODE_CHATTER_REVERSALS}. */
        public static double ANTIPODE_CHATTER_SECONDS = 1.0;

        /**
         * Most run-time servo direction flips allowed in one OpMode. One flip fixes a
         * wrong flag. If the monitor wants more than this, something else is wrong (the
         * encoder is slipping or reading another mechanism), so the turret is stopped
         * instead of being flipped back and forth.
         */
        public static int MAX_AUTO_FLIPS = 2;

        /**
         * Encoder monitor. While HOME or TRACKING is driving the servos with any power
         * meant to move the turret ({@link #MIN_COMMAND_POWER} or more), the encoder count
         * must change. If it moves by less than {@link #ENCODER_STALL_MIN_TICKS} for
         * {@link #ENCODER_STALL_SECONDS} (at or above this power) or for
         * {@link #ENCODER_STALL_SLOW_SECONDS} (below this power), the turret is not being
         * measured (encoder cable out, wrong port) or cannot move. The servos are then
         * stopped instead of spinning open-loop, and the Driver Station shows
         * "TURRET STOPPED: ENCODER NOT COUNTING". Manual jog (Dpad Left / Right) still
         * works; Gamepad 2 Dpad Down or Up clears the stop and retries.
         */
        public static double ENCODER_STALL_MIN_POWER = 0.30;

        /** See {@link #ENCODER_STALL_MIN_POWER}. */
        public static double ENCODER_STALL_SECONDS = 0.5;

        /**
         * See {@link #ENCODER_STALL_MIN_POWER}. Longer than the fast time so a turret that
         * is slow to break away at the minimum power is not stopped by mistake. If a turret
         * with a WORKING encoder gets stopped a degree or two short of the target, the
         * minimum power is too weak to move it: measure {@link #SERVO_DEADBAND_POWER}.
         */
        public static double ENCODER_STALL_SLOW_SECONDS = 1.0;

        /**
         * See {@link #ENCODER_STALL_MIN_POWER}. About half a degree of turret travel. More
         * than one count, so an encoder with one dead channel (the count flickers by 1)
         * still counts as not counting.
         */
        public static int ENCODER_STALL_MIN_TICKS = 30;

        /**
         * No-load speed of ONE turret servo at full power, in RPM, from its spec sheet.
         * Spec sheets usually give seconds per 60 degrees: RPM = 10 / (seconds per 60 degrees).
         * Use the figure for the voltage the servos actually run at.
         */
        // 230 servo RPM / 2.75 = 83.63 RPM at the turret (goBILDA Super Speed, near no load).
        // Do not lower this back to a placeholder: too low makes the turret overshoot.
        public static final double SERVO_FREE_SPEED_RPM = 230.0;

        /**
         * Turret speed (radians/second) at power 1.0, from the servo speed and the gear
         * ratio. The encoder measures the real angle, so this no longer affects aiming
         * accuracy. It only caps how fast a target may appear to move for the {@link #KV}
         * feedforward and sizes {@link #KV} itself.
         */
        public static double RAD_PER_SEC_AT_FULL_POWER =
                SERVO_FREE_SPEED_RPM * 2.0 * Math.PI / 60.0 / GEAR_RATIO;

        /**
         * Servo power at or below which the turret does NOT move (servo dead zone plus
         * turret friction). Used to size {@link #MIN_COMMAND_POWER} and {@link #KF}.
         *
         * <p>To measure: command the turret servos at a fixed low power and raise it in
         * small steps until the turret just starts to turn in both directions; use the
         * larger of the two values.
         *
         * <p>This one stays a code-only number: {@link #MIN_COMMAND_POWER}, {@link #KF} and
         * {@link #KV} START from it but are separate Panels numbers, so after measuring it
         * edit those three too.
         */
        // TODO(team): measure on the robot (0.08 is only a placeholder)
        public static final double SERVO_DEADBAND_POWER = 0.08;

        /**
         * Smallest power used for a correction TOWARD the target while the turret is outside
         * {@link #ANGLE_TOLERANCE_DEGREES}. Must stay above {@link #SERVO_DEADBAND_POWER} so
         * the correction actually moves the turret. While the target is moving, weaker (or
         * zero) power can still be sent: feedforward in the other direction is left alone,
         * and a turret that is ahead of a target coming toward it just waits. Raising this
         * makes the turret step in bigger jumps and it can start to hunt back and forth.
         */
        public static double MIN_COMMAND_POWER = SERVO_DEADBAND_POWER + 0.04;

        /**
         * Time constant (seconds) of the low-pass filter on the target's angular velocity,
         * which feeds {@link #KV}. Larger is smoother but lags more; 0 turns the filter off.
         */
        public static double TARGET_VELOCITY_FILTER_SECONDS = 0.10;

        /**
         * Target angular speed (degrees/second) above which the target counts as MOVING.
         * While it is moving, the turret keeps following with feedforward even inside
         * {@link #ANGLE_TOLERANCE_DEGREES} instead of stopping dead, so it does not
         * stop-start while the chassis spins. Below this speed the turret stops once aimed.
         */
        public static double TARGET_MOVING_THRESHOLD_DEG_SEC = 10.0;

        /**
         * Longest time (milliseconds) the TeleOp shoot sequence waits for the turret to
         * finish aiming before it fires anyway. Only applies while the turret is TRACKING.
         */
        public static double AIM_WAIT_TIMEOUT_MS = 750.0;

        /**
         * Turret pivot offset from the robot's localization center in inches
         * (+X is robot forward, +Y is robot left).
         */
        // Measured: the pivot is on the robot's centerline, 4.37 in behind the center.
        // Back is -X here (+X is robot forward), so the 4.37 in goes in X, not Y.
        public static double OFFSET_X_INCHES = -4.37;
        public static double OFFSET_Y_INCHES = 0.0;

        /**
         * The two hive sides in Pedro Pathing inches. The turret aims at the TOP side when the
         * robot is above SIDE_SWITCH_Y_INCHES and at the BOTTOM side when it is below.
         *
         * <p>Frame: the same one as {@link Field#START_POSE} and the autonomous paths, with
         * the origin at a field corner and both axes running 0 to 144 inches (NOT the
         * center-origin -72 to 72 frame). Every turret target must be given in this frame.
         */
        // Red HIVE cell openings from the TU13 manual: X is the HIVE center line (72 - 25.5 / 2). Y is
        // estimated from the CELL dimensions and may be a few inches off.
        public static double TOP_TARGET_X_INCHES = 59.25;
        public static double TOP_TARGET_Y_INCHES = 91;
        public static double BOTTOM_TARGET_X_INCHES = 59.25;
        public static double BOTTOM_TARGET_Y_INCHES = 53;

        /** Y position (inches) where the aimed side switches; 72 is the middle of a 144-inch field. */
        public static double SIDE_SWITCH_Y_INCHES = 72.0;

        /** Dead band (inches) around the switch line so the target does not flicker. */
        public static double SIDE_HYSTERESIS_INCHES = 3.0;

        /**
         * Chassis-relative angle (degrees) the turret turns to and holds in HOME mode
         * (Gamepad 2 Dpad Up). 0 is straight ahead on the robot, + is counterclockwise (left).
         */
        public static double HOME_ANGLE_DEGREES = 0.0;

        /**
         * Turret angle (degrees, chassis-relative: 0 = straight ahead, + = counterclockwise /
         * left) the turret turns to and holds at the START of a run, when
         * {@link #HOLD_START_ANGLE} is on. The hold ends at the first shot (the turret then
         * tracks the hive) or when TeleOp's Gamepad 2 Dpad Down / Dpad Up is pressed.
         * Changing it in Panels moves the turret only at the next start.
         */
        public static double START_ANGLE_DEGREES = 90.0;

        /**
         * True: at Play the turret turns to {@link #START_ANGLE_DEGREES} on the ROBOT (90 = left of
         * straight ahead, NOT a field angle) and holds it until the first shot. False (default):
         * the turret tracks the hive from Play. With the robot facing the hive at the start
         * (heading 90), a turret pointing straight ahead already reads 90 as a FIELD angle (the
         * "TURRET GLOBAL ANGLE" line). The turret
         * must still be pointing straight forward at Init (that is where its zero is taken).
         * In TeleOp the hold only happens when TeleOp is started on its own; straight after
         * an autonomous the turret keeps tracking.
         */
        public static boolean HOLD_START_ANGLE = false;

        /**
         * Whether soft rotation limits are enforced to prevent wire binding. {@code false}
         * means the turret spins without limit and always takes the shortest path to the
         * target. Set back to {@code true} if any cable can wrap around the turret.
         */
        public static boolean USE_SOFT_LIMITS = false;

        /**
         * Allowed turret angles relative to the chassis (0 = forward, + = counterclockwise).
         * Only used while {@link #USE_SOFT_LIMITS} is {@code true}.
         */
        // TODO(team): measure safe mechanical rotation limits in degrees
        public static double MIN_ANGLE_DEGREES = -180.0;
        public static double MAX_ANGLE_DEGREES = 180.0;

        /**
         * Servo power cap in [0, 1], and the power used for the fast part of every move
         * (anything farther from the target than {@link #SLOWDOWN_START_DEGREES}).
         * Start low (0.3 to 0.5) for first tests.
         *
         * <p>The slow-down ramp counts DOWN from this power, so changing MAX_POWER shifts
         * the power at every distance inside the slow zone by the same amount. Re-tune
         * {@link #SLOWDOWN_START_DEGREES} and {@link #SLOWDOWN_POWER_PER_DEGREE} every time
         * this changes. At a low MAX_POWER the values tuned for 0.9 make the turret crawl
         * at minimum power for a long way (at 0.4 with 0.018 per degree, a
         * SLOWDOWN_START_DEGREES of about 17 instead of 45 removes the crawl).
         */
        // TODO(team): raise in steps of 0.1 once the turret behaves, re-tuning the slow-down each time
        public static double MAX_POWER = 1;

        /**
         * TURNING SPEED PROFILE, knob 1 of 2: how far from the target (degrees) the turret
         * STARTS slowing down.
         *
         * <p>Farther from the target than this, the turret runs flat out at
         * {@link #MAX_POWER}. Once it is closer than this, the power is reduced by
         * {@link #SLOWDOWN_POWER_PER_DEGREE} for every degree it gets closer, but never
         * below {@link #MIN_COMMAND_POWER}. Inside {@link #ANGLE_TOLERANCE_DEGREES} it stops.
         *
         * <p>Tuning: if the turret OVERSHOOTS the target and comes back, make this BIGGER so
         * it starts braking earlier. If it slows down too early and wastes time, make it
         * smaller.
         *
         * <p>The two knobs are linked. The power only gets down to the minimum before the
         * target if {@code SLOWDOWN_START_DEGREES * SLOWDOWN_POWER_PER_DEGREE} is at least
         * {@code MAX_POWER - MIN_COMMAND_POWER} (0.75 with the values here; 45 x 0.018 is
         * 0.81). A turret that arrives above the minimum power does not stop: it swings
         * back and forth across the target. So when this is made smaller the code makes
         * the slow-down steeper by itself to keep that from happening (see
         * {@link #SLOWDOWN_POWER_PER_DEGREE}); a very small zone therefore means very
         * hard braking, and a heavy turret will still overshoot it.
         */
        // TODO(team): tune on the robot
        public static double SLOWDOWN_START_DEGREES = 70.0;

        /**
         * TURNING SPEED PROFILE, knob 2 of 2: how quickly the turret slows down once it is
         * inside {@link #SLOWDOWN_START_DEGREES}, as servo power removed per degree closer
         * to the target.
         *
         * <p>Power at a given distance inside the zone is
         * {@code MAX_POWER - SLOWDOWN_POWER_PER_DEGREE * (SLOWDOWN_START_DEGREES - distance)},
         * held at {@link #MIN_COMMAND_POWER} once it gets that low. With the values here
         * (0.9 max, 45 degrees, 0.018 per degree, 0.15 min) the power is 0.9 at 45 degrees,
         * 0.45 at 20 degrees, 0.27 at 10 degrees, and reaches the 0.15 minimum at about
         * 3.3 degrees, then creeps the rest of the way.
         *
         * <p>Tuning: a BIGGER number brakes harder, so the turret reaches the slow creep
         * sooner and travels the last part slowly (safe, but slower). A SMALLER number
         * brakes more gently and saves time.
         *
         * <p>There is a lowest value that can work:
         * {@code (MAX_POWER - MIN_COMMAND_POWER) / SLOWDOWN_START_DEGREES} (0.0167 with the
         * values here). That value reaches the minimum power exactly at the target. Below
         * it the turret would still be driving hard when it arrives and would swing back
         * and forth across the target without stopping, so the code never uses less than
         * that: a number smaller than the limit (or 0) simply behaves like the limit.
         * Staying about 10 percent above it, as 0.018 does, leaves a short creep at the end.
         */
        // TODO(team): tune on the robot
        public static double SLOWDOWN_POWER_PER_DEGREE = 0.012;

        /**
         * Extra controller terms on top of the turning speed profile above. The profile
         * decides the power from the distance to the target; these add to it.
         *
         * <p>KI and KD are off (0). Add a little KD only if the turret still overshoots
         * after the two slow-down knobs are tuned. If the turret stops short of the target,
         * measure {@link #SERVO_DEADBAND_POWER} first (it is set too low); KI would also
         * fix it, but KI builds up during every long move and makes the turret overshoot more.
         *
         * <p>KF is the breakaway power: the power needed just to start the turret moving.
         * It is used when the turret is already aimed and only has to keep pace with a
         * moving target.
         *
         * <p>KV is the velocity feedforward (power per rad/s of target motion), sized so
         * full turret speed takes about full servo power. It lets the turret keep pace
         * with the target while the chassis spins instead of trailing behind it. Set to
         * 0 to turn it off.
         */
        // TODO(team): tune on the robot
        public static double KI = 0.0;
        public static double KD = 0.0;
        public static double KV = (1.0 - SERVO_DEADBAND_POWER) / RAD_PER_SEC_AT_FULL_POWER;
        public static double KF = SERVO_DEADBAND_POWER;

        /** Maximum integral accumulation (radians * seconds). */
        public static double MAX_INTEGRAL = 0.5;

        /**
         * Angle error deadband (degrees) within which the turret counts as aimed. Too small
         * and the turret hunts left and right around the target, because one correction
         * carries it past the band.
         */
        public static double ANGLE_TOLERANCE_DEGREES = 1.5;

        /**
         * Degrees. Once aimed on a stationary target, the turret stays still until the error
         * exceeds this. Must be larger than ANGLE_TOLERANCE_DEGREES. It has to be wider than
         * ONE correction kick: the degrees the turret moves in one loop at MIN_COMMAND_POWER,
         * plus about 1 degree.
         */
        public static double ANGLE_EXIT_TOLERANCE_DEGREES = 3.5;

        /**
         * Degrees. While the target is not moving, the turret keeps aiming at the same angle
         * until the computed target drifts more than this from it. This stops small pose
         * noise from moving the setpoint every loop, which made the turret twitch. Larger
         * is steadier but can leave the aim up to this much off; 0 turns it off.
         */
        public static double TARGET_HOLD_DEGREES = 0.5;

        /**
         * True: while a shot is being fed (gate open, balls leaving) the turret gets zero
         * power and does not move at all. The shot code turns this on when the gate opens
         * and off when the gate closes. False: the turret keeps correcting during the shot.
         */
        public static boolean FREEZE_DURING_SHOT = true;

        /**
         * Seconds. Stops overshoot: when the turret, at the speed the encoder measures, would
         * reach the tolerance band within this time, the power is cut and it coasts in. Covers
         * one loop of delay plus the coast after the power is cut.
         *
         * <p>Tuning: if the turret still swings past the target and comes back, make this
         * BIGGER. If it stops short and creeps in with small steps, make it smaller. 0 turns
         * it off.
         */
        public static double STOP_LOOKAHEAD_SECONDS = 0.08;
    }

    /**
     * Gamepad 1 Triangle in Main TeleOp: the chassis turns to face the hive (see
     * {@link ChassisAligner}). It points the robot's center at the hive (no turret pivot offset), using the hive coordinates and side switch in
     * {@link Turret}.
     *
     * <p>Tunable from Panels (RobotConstants > ChassisAlign). Panels edits are NOT saved
     * to this file and are lost when the Robot Controller app restarts: when a value is
     * right, copy it here.
     */
    @Configurable
    public static final class ChassisAlign {
        /**
         * True holds the turret straight ahead while aligning, so the chassis does all the
         * aiming. False leaves the turret doing whatever it was doing.
         */
        public static boolean HOLD_TURRET_STRAIGHT = true;

        /**
         * NEW align method, on or off. On: Gamepad 1 Triangle is HOLD to align. While it is
         * held, Pedro's follower holds the spot the robot was at when it was pressed and turns
         * to the aim heading with the tuned Pedro position and heading controllers. Letting go
         * gives driving back at once. If both methods are on, this one is used.
         */
        public static boolean FOLLOWER_HOLD_ENABLED = true;

        /**
         * OLD align method, on or off. On: Gamepad 1 Triangle toggles the hand-made turn
         * controller (KP, KD, KS below); the left stick still drives, the turn stick cancels.
         * Used only while {@link #FOLLOWER_HOLD_ENABLED} is false. With both off, Triangle
         * does nothing.
         */
        public static boolean OLD_ALIGN_ENABLED = false;

        // TODO(team): tune the values below on the robot
        /** Turn power per radian of heading error. Raise if slow, lower if it overshoots. */
        public static double KP = 1.6;
        /** Turn power per radian/second of error change. Damps overshoot. */
        public static double KD = 0.12;
        /** Turn power added toward the target to overcome friction. Raise if it stops short. */
        public static double KS = 0.08;
        /** Largest turn power used while aligning, in [0, 1]. */
        public static double MAX_TURN_POWER = 0.6;
        /** Heading error (degrees) at which the robot counts as aligned and stops turning. */
        public static double TOLERANCE_DEGREES = 1.0;
        /** Once aligned, it stays still until the error exceeds this (degrees). */
        public static double EXIT_TOLERANCE_DEGREES = 2.0;
        /**
         * Constant correction to the aim, degrees. Positive turns the robot further left.
         * Only matters on a half of the field with no tuned spot in
         * {@link ChassisAlignTable}; the tuned spots replace it there.
         */
        public static double TRIM_DEGREES = 0.0;
    }

    /**
     * The shooting spots of Main TeleOp, each with its own flywheel RPM, Kp (P value, volts
     * per RPM of error, both wheels) and turret direction. While the robot is within
     * {@link #RELEASE_DISTANCE_INCHES} of a spot, the flywheels run at exactly that spot's RPM
     * and Kp and the turret uses exactly that spot's correction, instead of the values
     * {@link ShooterRPMTable} and {@link TurretAngleTable} blend from all the spots.
     *
     * <p>The spots are the measured spots of {@link ShooterSettings} (A to H on the bottom
     * half, TOP_A to TOP_E on the top half) and the four drive-to-pose buttons of Gamepad 1.
     * The X, Y and heading of a measured spot are set in {@link ShooterSettings}.
     *
     * <ul>
     *    <li>RPM: 0 means the spot has no RPM of its own and {@link ShooterRPMTable} is used.
     *        A spot's RPM is used as it is, without the table's MIN_RPM and MAX_RPM.</li>
     *    <li>KP: 0 uses the Kp values in {@link OuttakeControllerConfig}.</li>
     *    <li>TURRET: the direction the turret points when the balls score from the spot, in
     *        field degrees (turret angle on the robot plus robot heading). Off the exact
     *        spot the turret keeps aiming at the hive and only the spot's correction is kept,
     *        so it does not matter which way the robot faces. NaN (NOT_MEASURED) means the
     *        spot has no direction of its own and {@link TurretAngleTable} is used.</li>
     * </ul>
     *
     * <p>A drive-to-pose button also switches the flywheels to its spot's RPM as soon as it is
     * pressed, until the robot is farther than {@link #RELEASE_DISTANCE_INCHES} from that spot
     * and no longer driving to it. {@code ShooterRPMTable.TUNING_MODE} and
     * {@code TurretAngleTable.TUNING_MODE} override the spots.
     *
     * <p>Tunable from Panels (RobotConstants > ShotSpots). The measured spots start from
     * {@link ShooterSettings}, and so do {@link ShooterRPMTable}'s points: a Panels edit here
     * changes the value used near the spot, not the table's. Panels edits are NOT saved to
     * this file and are lost when the Robot Controller app restarts: when a value is right,
     * copy it into {@link ShooterSettings}.
     */
    @Configurable
    public static final class ShotSpots {
        /**
         * True uses a spot's values whenever the robot is near it. False uses a spot only
         * after its drive-to-pose button, and only its RPM and Kp (as before).
         */
        public static boolean USE_WHEN_NEAR = true;

        /** How far (inches) from a spot the robot can be and still use its values. */
        public static double RELEASE_DISTANCE_INCHES = 5.0;

        // ---- Drive-to-pose buttons. RPM 0 and TURRET NaN: the measured spots are used. ----

        /** Gamepad 1 Dpad Right: {@link Field#BOTTOM_ANGLE_SHOOT}. */
        public static double BOTTOM_ANGLE_SHOOT_RPM = ShooterSettings.DPAD_RIGHT_RPM;
        public static double BOTTOM_ANGLE_SHOOT_KP = ShooterSettings.DPAD_RIGHT_P;
        public static double BOTTOM_ANGLE_SHOOT_TURRET = ShooterSettings.DPAD_RIGHT_TURRET;

        /** Gamepad 1 Dpad Left: {@link Field#TOP_ANGLE_SHOOT}. */
        public static double TOP_ANGLE_SHOOT_RPM = ShooterSettings.DPAD_LEFT_RPM;
        public static double TOP_ANGLE_SHOOT_KP = ShooterSettings.DPAD_LEFT_P;
        public static double TOP_ANGLE_SHOOT_TURRET = ShooterSettings.DPAD_LEFT_TURRET;

        /** Gamepad 1 Square: {@link Field#BOTTOM_SHOOT}. */
        public static double BOTTOM_SHOOT_RPM = ShooterSettings.SQUARE_RPM;
        public static double BOTTOM_SHOOT_KP = ShooterSettings.SQUARE_P;
        public static double BOTTOM_SHOOT_TURRET = ShooterSettings.SQUARE_TURRET;

        /** Gamepad 1 Circle: {@link Field#OPPOSE_POSE}. */
        public static double OPPOSE_POSE_RPM = ShooterSettings.CIRCLE_RPM;
        public static double OPPOSE_POSE_KP = ShooterSettings.CIRCLE_P;
        public static double OPPOSE_POSE_TURRET = ShooterSettings.CIRCLE_TURRET;

        // ---- Measured spots of ShooterSettings: A to H (bottom half, F to H are spares) ----
        // ---- and TOP_A to TOP_E (top half).                                              ----

        public static double A_RPM = ShooterSettings.A_RPM;
        public static double A_KP = ShooterSettings.A_P;
        public static double A_TURRET = ShooterSettings.A_TURRET;

        public static double B_RPM = ShooterSettings.B_RPM;
        public static double B_KP = ShooterSettings.B_P;
        public static double B_TURRET = ShooterSettings.B_TURRET;

        public static double C_RPM = ShooterSettings.C_RPM;
        public static double C_KP = ShooterSettings.C_P;
        public static double C_TURRET = ShooterSettings.C_TURRET;

        public static double D_RPM = ShooterSettings.D_RPM;
        public static double D_KP = ShooterSettings.D_P;
        public static double D_TURRET = ShooterSettings.D_TURRET;

        public static double E_RPM = ShooterSettings.E_RPM;
        public static double E_KP = ShooterSettings.E_P;
        public static double E_TURRET = ShooterSettings.E_TURRET;

        public static double F_RPM = ShooterSettings.F_RPM;
        public static double F_KP = ShooterSettings.F_P;
        public static double F_TURRET = ShooterSettings.F_TURRET;

        public static double G_RPM = ShooterSettings.G_RPM;
        public static double G_KP = ShooterSettings.G_P;
        public static double G_TURRET = ShooterSettings.G_TURRET;

        public static double H_RPM = ShooterSettings.H_RPM;
        public static double H_KP = ShooterSettings.H_P;
        public static double H_TURRET = ShooterSettings.H_TURRET;

        public static double TOP_A_RPM = ShooterSettings.TOP_A_RPM;
        public static double TOP_A_KP = ShooterSettings.TOP_A_P;
        public static double TOP_A_TURRET = ShooterSettings.TOP_A_TURRET;

        public static double TOP_B_RPM = ShooterSettings.TOP_B_RPM;
        public static double TOP_B_KP = ShooterSettings.TOP_B_P;
        public static double TOP_B_TURRET = ShooterSettings.TOP_B_TURRET;

        public static double TOP_C_RPM = ShooterSettings.TOP_C_RPM;
        public static double TOP_C_KP = ShooterSettings.TOP_C_P;
        public static double TOP_C_TURRET = ShooterSettings.TOP_C_TURRET;

        public static double TOP_D_RPM = ShooterSettings.TOP_D_RPM;
        public static double TOP_D_KP = ShooterSettings.TOP_D_P;
        public static double TOP_D_TURRET = ShooterSettings.TOP_D_TURRET;

        public static double TOP_E_RPM = ShooterSettings.TOP_E_RPM;
        public static double TOP_E_KP = ShooterSettings.TOP_E_P;
        public static double TOP_E_TURRET = ShooterSettings.TOP_E_TURRET;
    }

    /**
     * Two-position flower ramp servo.
     *
     * <p>Servo positions are unitless in {@code [0.0, 1.0]}. 0.0 and 1.0
     * are the mechanical ends of travel; measure the two poses you actually
     * want and put them here.
     *
     * <p>Tunable from Panels (RobotConstants > FlowerRamp). Panels edits are NOT saved
     * to this file and are lost when the Robot Controller app restarts: when a position
     * is right, copy the number here.
     */
    @Configurable
    public static final class FlowerRamp {
        public static final String NAME = "flower";

        /**
         * Flower up. Used at init so the mechanism starts in a known place.
         */
        // TODO(team): measure this on the robot
        public static double FLOWER_UP = 0.95;

        /**
         * Flower down: the pickup position.
         */
        // TODO(team): measure this on the robot
        public static double FLOWER_DOWN = .47;
    }

    /**
     * The four flower pickup poses Main TeleOp drives to with Gamepad 1 R1 (the right bumper).
     * It picks the one nearest the robot, drives there, then lowers the flower ramp to
     * {@link FlowerRamp#FLOWER_DOWN}.
     *
     * <p>X and Y are inches in the Pedro field frame, HEADING is degrees. A spot whose X, Y
     * or HEADING is {@code NaN} is not set yet and is skipped.
     */
    @Configurable
    public static final class FlowerSpots {
        public static double LEFT_X = 21.0;
        public static double LEFT_Y = 49.0;
        public static double LEFT_HEADING = 180.0;

        public static double TOP_X = 49.0;
        public static double TOP_Y = 119.0;
        public static double TOP_HEADING = 90.0;

        public static double RIGHT_X = 119.0;
        public static double RIGHT_Y = 92.0;
        public static double RIGHT_HEADING = 0.0;

        public static double BOTTOM_X = 91.0;
        public static double BOTTOM_Y = 21.0;
        public static double BOTTOM_HEADING = 270.0;
    }

    /**
     * Fixed shot values for both 3 tip autos ({@code Auto_3_Tip} and
     * {@code Auto_3_Tip_Alliance_First}). Every shot has its OWN flywheel RPM, P and turret
     * angle: the autos use no RPM table, no shooter calculator and no turret angle table.
     *
     * <p>The turret holds TURRET_DEG as a fixed angle on the robot (0 = straight forward,
     * positive = left / counterclockwise), it does not track the hive. The flywheels and the
     * turret switch to the next shot's values right after the previous shot, so they are
     * ready when the robot arrives.
     *
     * <p>TODO(team): the values below are PLACEHOLDERS (RPM and P from the old 2 tip auto,
     * turret straight forward). Measure each shot and put the real numbers here. Panels edits
     * are lost when the Robot Controller app restarts: copy the good ones into this file.
     */
    @Configurable
    public static final class ThreeTipShots {
        // ---- Preload shot, taken at the start ----
        @Sorter(sort = 10) public static double PRELOAD_RPM = 1775;
        @Sorter(sort = 20) public static double PRELOAD_P = 0.0318;
        @Sorter(sort = 30) public static double PRELOAD_TURRET_DEG = 0;

        // ---- TOP_ANGLE_SHOOT_1 ----
        @Sorter(sort = 40) public static double TOP_SHOOT_1_RPM = 1775;
        @Sorter(sort = 50) public static double TOP_SHOOT_1_P = 0.032;
        @Sorter(sort = 60) public static double TOP_SHOOT_1_TURRET_DEG = 0;

        // ---- TOP_ANGLE_SHOOT_2 ----
        @Sorter(sort = 70) public static double TOP_SHOOT_2_RPM = 1775;
        @Sorter(sort = 80) public static double TOP_SHOOT_2_P = 0.032;
        @Sorter(sort = 90) public static double TOP_SHOOT_2_TURRET_DEG = 0;

        // ---- BOTTOM_ANGLE_SHOOT_1 ----
        @Sorter(sort = 100) public static double BOTTOM_SHOOT_1_RPM = 1775;
        @Sorter(sort = 110) public static double BOTTOM_SHOOT_1_P = 0.032;
        @Sorter(sort = 120) public static double BOTTOM_SHOOT_1_TURRET_DEG = 0;

        // ---- BOTTOM_ANGLE_SHOOT_2 ----
        @Sorter(sort = 130) public static double BOTTOM_SHOOT_2_RPM = 1775;
        @Sorter(sort = 140) public static double BOTTOM_SHOOT_2_P = 0.032;
        @Sorter(sort = 150) public static double BOTTOM_SHOOT_2_TURRET_DEG = 0;
    }

    /**
     * Path points for {@code Auto_3_Tip} (garden, top flower, left flower, alliance pickup, park).
     * Every pose (X and Y in inches, HEADING_DEG in degrees, Pedro field frame), every Bezier
     * control point (X and Y only) and every heading split along a path (0 to 1 of the path
     * where the heading style changes) is here, in the order of the path file.
     *
     * <p>Edit them in Panels (RobotConstants > ThreeTipPoints) before Play. Panels edits are lost
     * when the Robot Controller app restarts: copy the good values into this file.
     */
    @Configurable
    public static final class ThreeTipPoints {
        /** Delay before the flower ramp goes up while the robot drives to a shoot spot. */
        @Sorter(sort = 10) public static double FLOWER_UP_DELAY_MS = 200;

        // ---- START ----
        @Sorter(sort = 20) public static double START_X = 30;
        @Sorter(sort = 30) public static double START_Y = 8;
        @Sorter(sort = 40) public static double START_HEADING_DEG = 90;

        // ---- GO_TO_GARDEN ----
        @Sorter(sort = 50) public static double GO_TO_GARDEN_X = 11;
        @Sorter(sort = 60) public static double GO_TO_GARDEN_Y = 15;
        @Sorter(sort = 70) public static double GO_TO_GARDEN_HEADING_DEG = 270;

        // ---- GO_TO_GARDEN_CONTROL_1 ----
        @Sorter(sort = 80) public static double GO_TO_GARDEN_CONTROL_1_X = 31.201;
        @Sorter(sort = 90) public static double GO_TO_GARDEN_CONTROL_1_Y = 12.8847;

        // ---- INTAKE_GARDEN ----
        @Sorter(sort = 100) public static double INTAKE_GARDEN_X = 11;
        @Sorter(sort = 110) public static double INTAKE_GARDEN_Y = 11;
        @Sorter(sort = 120) public static double INTAKE_GARDEN_HEADING_DEG = 270;

        // ---- GO_TO_TOP_ANGLE_SHOOT_1 ----
        @Sorter(sort = 130) public static double GO_TO_TOP_ANGLE_SHOOT_1_X = 32;
        @Sorter(sort = 140) public static double GO_TO_TOP_ANGLE_SHOOT_1_Y = 128;
        @Sorter(sort = 150) public static double GO_TO_TOP_ANGLE_SHOOT_1_HEADING_DEG = 304;

        // ---- GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_1_START ----
        @Sorter(sort = 160) public static double GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_1_START_X = 32;
        @Sorter(sort = 170) public static double GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_1_START_Y = 128;
        @Sorter(sort = 180) public static double GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_1_START_HEADING_DEG = 270;

        // ---- GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_1_END ----
        @Sorter(sort = 190) public static double GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_1_END_X = 32;
        @Sorter(sort = 200) public static double GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_1_END_Y = 128;
        @Sorter(sort = 210) public static double GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_1_END_HEADING_DEG = 260;

        // ---- GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_3_START ----
        @Sorter(sort = 220) public static double GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_3_START_X = 32;
        @Sorter(sort = 230) public static double GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_3_START_Y = 128;
        @Sorter(sort = 240) public static double GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_3_START_HEADING_DEG = 259.8245;

        // ---- GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_3_END ----
        @Sorter(sort = 250) public static double GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_3_END_X = 32;
        @Sorter(sort = 260) public static double GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_3_END_Y = 128;
        @Sorter(sort = 270) public static double GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_3_END_HEADING_DEG = 304;

        // ---- GO_TO_TOP_FLOWER_START ----
        @Sorter(sort = 280) public static double GO_TO_TOP_FLOWER_START_X = 32;
        @Sorter(sort = 290) public static double GO_TO_TOP_FLOWER_START_Y = 128;
        @Sorter(sort = 300) public static double GO_TO_TOP_FLOWER_START_HEADING_DEG = 304;

        // ---- GO_TO_TOP_FLOWER ----
        @Sorter(sort = 310) public static double GO_TO_TOP_FLOWER_X = 49;
        @Sorter(sort = 320) public static double GO_TO_TOP_FLOWER_Y = 119;
        @Sorter(sort = 330) public static double GO_TO_TOP_FLOWER_HEADING_DEG = 90;

        // ---- INTAKE_TOP_FLOWER ----
        @Sorter(sort = 340) public static double INTAKE_TOP_FLOWER_X = 49;
        @Sorter(sort = 350) public static double INTAKE_TOP_FLOWER_Y = 127;
        @Sorter(sort = 360) public static double INTAKE_TOP_FLOWER_HEADING_DEG = 90;

        // ---- GO_TO_TOP_ANGLE_SHOOT_2_START ----
        @Sorter(sort = 370) public static double GO_TO_TOP_ANGLE_SHOOT_2_START_X = 49;
        @Sorter(sort = 380) public static double GO_TO_TOP_ANGLE_SHOOT_2_START_Y = 127;
        @Sorter(sort = 390) public static double GO_TO_TOP_ANGLE_SHOOT_2_START_HEADING_DEG = 90;

        // ---- GO_TO_TOP_ANGLE_SHOOT_2 ----
        @Sorter(sort = 400) public static double GO_TO_TOP_ANGLE_SHOOT_2_X = 32;
        @Sorter(sort = 410) public static double GO_TO_TOP_ANGLE_SHOOT_2_Y = 128;
        @Sorter(sort = 420) public static double GO_TO_TOP_ANGLE_SHOOT_2_HEADING_DEG = 304;

        // ---- GO_TO_TOP_ANGLE_SHOOT_2_CONTROL_1 ----
        @Sorter(sort = 430) public static double GO_TO_TOP_ANGLE_SHOOT_2_CONTROL_1_X = 39.3396;
        @Sorter(sort = 440) public static double GO_TO_TOP_ANGLE_SHOOT_2_CONTROL_1_Y = 129.8733;

        // ---- GO_TO_LEFT_FLOWER ----
        @Sorter(sort = 450) public static double GO_TO_LEFT_FLOWER_X = 21;
        @Sorter(sort = 460) public static double GO_TO_LEFT_FLOWER_Y = 49;
        @Sorter(sort = 470) public static double GO_TO_LEFT_FLOWER_HEADING_DEG = 180;

        // ---- GO_TO_LEFT_FLOWER_SEGMENT_2_START ----
        @Sorter(sort = 480) public static double GO_TO_LEFT_FLOWER_SEGMENT_2_START_X = 21;
        @Sorter(sort = 490) public static double GO_TO_LEFT_FLOWER_SEGMENT_2_START_Y = 49;
        @Sorter(sort = 500) public static double GO_TO_LEFT_FLOWER_SEGMENT_2_START_HEADING_DEG = 262.2629;

        // ---- GO_TO_LEFT_FLOWER_SEGMENT_2_END ----
        @Sorter(sort = 510) public static double GO_TO_LEFT_FLOWER_SEGMENT_2_END_X = 21;
        @Sorter(sort = 520) public static double GO_TO_LEFT_FLOWER_SEGMENT_2_END_Y = 49;
        @Sorter(sort = 530) public static double GO_TO_LEFT_FLOWER_SEGMENT_2_END_HEADING_DEG = 180;

        // ---- INTAKE_LEFT_FLOWER ----
        @Sorter(sort = 540) public static double INTAKE_LEFT_FLOWER_X = 16.5;
        @Sorter(sort = 550) public static double INTAKE_LEFT_FLOWER_Y = 49;
        @Sorter(sort = 560) public static double INTAKE_LEFT_FLOWER_HEADING_DEG = 180;

        // ---- GO_TO_BOTTOM_ANGLE_SHOOT_1 ----
        @Sorter(sort = 570) public static double GO_TO_BOTTOM_ANGLE_SHOOT_1_X = 30;
        @Sorter(sort = 580) public static double GO_TO_BOTTOM_ANGLE_SHOOT_1_Y = 16;
        @Sorter(sort = 590) public static double GO_TO_BOTTOM_ANGLE_SHOOT_1_HEADING_DEG = 55;

        // ---- GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_1_START ----
        @Sorter(sort = 600) public static double GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_1_START_X = 30;
        @Sorter(sort = 610) public static double GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_1_START_Y = 16;
        @Sorter(sort = 620) public static double GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_1_START_HEADING_DEG = 180;

        // ---- GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_1_END ----
        @Sorter(sort = 630) public static double GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_1_END_X = 30;
        @Sorter(sort = 640) public static double GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_1_END_Y = 16;
        @Sorter(sort = 650) public static double GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_1_END_HEADING_DEG = 170;

        // ---- GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_START ----
        @Sorter(sort = 660) public static double GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_START_X = 30;
        @Sorter(sort = 670) public static double GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_START_Y = 16;
        @Sorter(sort = 680) public static double GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_START_HEADING_DEG = 170;

        // ---- GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_END ----
        @Sorter(sort = 690) public static double GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_END_X = 30;
        @Sorter(sort = 700) public static double GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_END_Y = 16;
        @Sorter(sort = 710) public static double GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_END_HEADING_DEG = 55;

        // ---- GO_TO_ALLIANCE_PICK_UP_ZONE ----
        @Sorter(sort = 720) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_X = 18.8077;
        @Sorter(sort = 730) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_Y = 63.5194;
        @Sorter(sort = 740) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_HEADING_DEG = 180;

        // ---- GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_1_START ----
        @Sorter(sort = 750) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_1_START_X = 18.8077;
        @Sorter(sort = 760) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_1_START_Y = 63.5194;
        @Sorter(sort = 770) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_1_START_HEADING_DEG = 55;

        // ---- GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_1_END ----
        @Sorter(sort = 780) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_1_END_X = 18.8077;
        @Sorter(sort = 790) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_1_END_Y = 63.5194;
        @Sorter(sort = 800) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_1_END_HEADING_DEG = 65;

        // ---- GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_3_START ----
        @Sorter(sort = 810) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_3_START_X = 18.8077;
        @Sorter(sort = 820) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_3_START_Y = 63.5194;
        @Sorter(sort = 830) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_3_START_HEADING_DEG = 91.9288;

        // ---- GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_3_END ----
        @Sorter(sort = 840) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_3_END_X = 18.8077;
        @Sorter(sort = 850) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_3_END_Y = 63.5194;
        @Sorter(sort = 860) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_3_END_HEADING_DEG = 180;

        // ---- INTAKE_ALLIANCE_POLLEN ----
        @Sorter(sort = 870) public static double INTAKE_ALLIANCE_POLLEN_X = 11.5579;
        @Sorter(sort = 880) public static double INTAKE_ALLIANCE_POLLEN_Y = 63.166;
        @Sorter(sort = 890) public static double INTAKE_ALLIANCE_POLLEN_HEADING_DEG = 182.7906;

        // ---- GO_TO_BOTTOM_ANGLE_SHOOT_2 ----
        @Sorter(sort = 900) public static double GO_TO_BOTTOM_ANGLE_SHOOT_2_X = 30;
        @Sorter(sort = 910) public static double GO_TO_BOTTOM_ANGLE_SHOOT_2_Y = 16;
        @Sorter(sort = 920) public static double GO_TO_BOTTOM_ANGLE_SHOOT_2_HEADING_DEG = 55;

        // ---- GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_START ----
        @Sorter(sort = 930) public static double GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_START_X = 30;
        @Sorter(sort = 940) public static double GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_START_Y = 16;
        @Sorter(sort = 950) public static double GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_START_HEADING_DEG = 180;

        // ---- GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_END ----
        @Sorter(sort = 960) public static double GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_END_X = 30;
        @Sorter(sort = 970) public static double GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_END_Y = 16;
        @Sorter(sort = 980) public static double GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_END_HEADING_DEG = 100;

        // ---- GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_3_START ----
        @Sorter(sort = 990) public static double GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_3_START_X = 30;
        @Sorter(sort = 1000) public static double GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_3_START_Y = 16;
        @Sorter(sort = 1010) public static double GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_3_START_HEADING_DEG = 100.8361;

        // ---- GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_3_END ----
        @Sorter(sort = 1020) public static double GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_3_END_X = 30;
        @Sorter(sort = 1030) public static double GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_3_END_Y = 16;
        @Sorter(sort = 1040) public static double GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_3_END_HEADING_DEG = 55;

        // ---- PARK ----
        @Sorter(sort = 1050) public static double PARK_X = 14;
        @Sorter(sort = 1060) public static double PARK_Y = 91;
        @Sorter(sort = 1070) public static double PARK_HEADING_DEG = 102.0426;

        // ---- Heading splits along the paths ----
        @Sorter(sort = 1080) public static double GO_TO_TOP_ANGLE_SHOOT_1_SPLIT_1 = 0.7951;
        @Sorter(sort = 1090) public static double GO_TO_TOP_ANGLE_SHOOT_1_SPLIT_2 = 0.8976;
        @Sorter(sort = 1100) public static double GO_TO_LEFT_FLOWER_SPLIT_1 = 0.8664;
        @Sorter(sort = 1110) public static double GO_TO_BOTTOM_ANGLE_SHOOT_1_SPLIT_1 = 0.5;
        @Sorter(sort = 1120) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SPLIT_1 = 0.0935;
        @Sorter(sort = 1130) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SPLIT_2 = 0.75;
        @Sorter(sort = 1140) public static double GO_TO_BOTTOM_ANGLE_SHOOT_2_SPLIT_1 = 0.1759;
        @Sorter(sort = 1150) public static double GO_TO_BOTTOM_ANGLE_SHOOT_2_SPLIT_2 = 0.75;
    }

    /**
     * Path points for {@code Auto_3_Tip_Alliance_First} (alliance pickup before the left flower).
     * Every pose (X and Y in inches, HEADING_DEG in degrees, Pedro field frame), every Bezier
     * control point (X and Y only) and every heading split along a path (0 to 1 of the path
     * where the heading style changes) is here, in the order of the path file.
     *
     * <p>Edit them in Panels (RobotConstants > ThreeTipAllnPoints) before Play. Panels edits are lost
     * when the Robot Controller app restarts: copy the good values into this file.
     */
    @Configurable
    public static final class ThreeTipAllnPoints {
        /** Delay before the flower ramp goes up while the robot drives to a shoot spot. */
        @Sorter(sort = 10) public static double FLOWER_UP_DELAY_MS = 200;

        // ---- START ----
        @Sorter(sort = 20) public static double START_X = 30;
        @Sorter(sort = 30) public static double START_Y = 8;
        @Sorter(sort = 40) public static double START_HEADING_DEG = 90;

        // ---- GO_TO_GARDEN ----
        @Sorter(sort = 50) public static double GO_TO_GARDEN_X = 11;
        @Sorter(sort = 60) public static double GO_TO_GARDEN_Y = 15;
        @Sorter(sort = 70) public static double GO_TO_GARDEN_HEADING_DEG = 270;

        // ---- GO_TO_GARDEN_CONTROL_1 ----
        @Sorter(sort = 80) public static double GO_TO_GARDEN_CONTROL_1_X = 31.201;
        @Sorter(sort = 90) public static double GO_TO_GARDEN_CONTROL_1_Y = 12.8847;

        // ---- INTAKE_GARDEN ----
        @Sorter(sort = 100) public static double INTAKE_GARDEN_X = 11;
        @Sorter(sort = 110) public static double INTAKE_GARDEN_Y = 11;
        @Sorter(sort = 120) public static double INTAKE_GARDEN_HEADING_DEG = 270;

        // ---- TOP_ANGLE_SHOOT_1 ----
        @Sorter(sort = 130) public static double TOP_ANGLE_SHOOT_1_X = 32;
        @Sorter(sort = 140) public static double TOP_ANGLE_SHOOT_1_Y = 128;
        @Sorter(sort = 150) public static double TOP_ANGLE_SHOOT_1_HEADING_DEG = 304;

        // ---- TOP_ANGLE_SHOOT_1_SEGMENT_1_START ----
        @Sorter(sort = 160) public static double TOP_ANGLE_SHOOT_1_SEGMENT_1_START_X = 32;
        @Sorter(sort = 170) public static double TOP_ANGLE_SHOOT_1_SEGMENT_1_START_Y = 128;
        @Sorter(sort = 180) public static double TOP_ANGLE_SHOOT_1_SEGMENT_1_START_HEADING_DEG = 270;

        // ---- TOP_ANGLE_SHOOT_1_SEGMENT_1_END ----
        @Sorter(sort = 190) public static double TOP_ANGLE_SHOOT_1_SEGMENT_1_END_X = 32;
        @Sorter(sort = 200) public static double TOP_ANGLE_SHOOT_1_SEGMENT_1_END_Y = 128;
        @Sorter(sort = 210) public static double TOP_ANGLE_SHOOT_1_SEGMENT_1_END_HEADING_DEG = 260;

        // ---- TOP_ANGLE_SHOOT_1_SEGMENT_3_START ----
        @Sorter(sort = 220) public static double TOP_ANGLE_SHOOT_1_SEGMENT_3_START_X = 32;
        @Sorter(sort = 230) public static double TOP_ANGLE_SHOOT_1_SEGMENT_3_START_Y = 128;
        @Sorter(sort = 240) public static double TOP_ANGLE_SHOOT_1_SEGMENT_3_START_HEADING_DEG = 259.8245;

        // ---- TOP_ANGLE_SHOOT_1_SEGMENT_3_END ----
        @Sorter(sort = 250) public static double TOP_ANGLE_SHOOT_1_SEGMENT_3_END_X = 32;
        @Sorter(sort = 260) public static double TOP_ANGLE_SHOOT_1_SEGMENT_3_END_Y = 128;
        @Sorter(sort = 270) public static double TOP_ANGLE_SHOOT_1_SEGMENT_3_END_HEADING_DEG = 304;

        // ---- GO_TO_TOP_FLOWER_START ----
        @Sorter(sort = 280) public static double GO_TO_TOP_FLOWER_START_X = 32;
        @Sorter(sort = 290) public static double GO_TO_TOP_FLOWER_START_Y = 128;
        @Sorter(sort = 300) public static double GO_TO_TOP_FLOWER_START_HEADING_DEG = 304;

        // ---- GO_TO_TOP_FLOWER ----
        @Sorter(sort = 310) public static double GO_TO_TOP_FLOWER_X = 49;
        @Sorter(sort = 320) public static double GO_TO_TOP_FLOWER_Y = 119;
        @Sorter(sort = 330) public static double GO_TO_TOP_FLOWER_HEADING_DEG = 90;

        // ---- INTAKE_TOP_FLOWER ----
        @Sorter(sort = 340) public static double INTAKE_TOP_FLOWER_X = 49;
        @Sorter(sort = 350) public static double INTAKE_TOP_FLOWER_Y = 127;
        @Sorter(sort = 360) public static double INTAKE_TOP_FLOWER_HEADING_DEG = 90;

        // ---- TOP_ANGLE_SHOOT_2 ----
        @Sorter(sort = 370) public static double TOP_ANGLE_SHOOT_2_X = 32;
        @Sorter(sort = 380) public static double TOP_ANGLE_SHOOT_2_Y = 128;
        @Sorter(sort = 390) public static double TOP_ANGLE_SHOOT_2_HEADING_DEG = 304;

        // ---- TOP_ANGLE_SHOOT_2_CONTROL_1 ----
        @Sorter(sort = 400) public static double TOP_ANGLE_SHOOT_2_CONTROL_1_X = 49.6027;
        @Sorter(sort = 410) public static double TOP_ANGLE_SHOOT_2_CONTROL_1_Y = 115.6797;

        // ---- TOP_ANGLE_SHOOT_2_SEGMENT_1_HEADING ----
        @Sorter(sort = 420) public static double TOP_ANGLE_SHOOT_2_SEGMENT_1_HEADING_X = 32;
        @Sorter(sort = 430) public static double TOP_ANGLE_SHOOT_2_SEGMENT_1_HEADING_Y = 128;
        @Sorter(sort = 440) public static double TOP_ANGLE_SHOOT_2_SEGMENT_1_HEADING_HEADING_DEG = 90;

        // ---- TOP_ANGLE_SHOOT_2_SEGMENT_2_START ----
        @Sorter(sort = 450) public static double TOP_ANGLE_SHOOT_2_SEGMENT_2_START_X = 32;
        @Sorter(sort = 460) public static double TOP_ANGLE_SHOOT_2_SEGMENT_2_START_Y = 128;
        @Sorter(sort = 470) public static double TOP_ANGLE_SHOOT_2_SEGMENT_2_START_HEADING_DEG = 90;

        // ---- TOP_ANGLE_SHOOT_2_SEGMENT_2_END ----
        @Sorter(sort = 480) public static double TOP_ANGLE_SHOOT_2_SEGMENT_2_END_X = 32;
        @Sorter(sort = 490) public static double TOP_ANGLE_SHOOT_2_SEGMENT_2_END_Y = 128;
        @Sorter(sort = 500) public static double TOP_ANGLE_SHOOT_2_SEGMENT_2_END_HEADING_DEG = 304;

        // ---- GO_TO_ALLIANCE_PICK_UP_ZONE ----
        @Sorter(sort = 510) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_X = 18;
        @Sorter(sort = 520) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_Y = 78;
        @Sorter(sort = 530) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_HEADING_DEG = 180;

        // ---- GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_2_START ----
        @Sorter(sort = 540) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_2_START_X = 18;
        @Sorter(sort = 550) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_2_START_Y = 78;
        @Sorter(sort = 560) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_2_START_HEADING_DEG = 254.3578;

        // ---- GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_2_END ----
        @Sorter(sort = 570) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_2_END_X = 18;
        @Sorter(sort = 580) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_2_END_Y = 78;
        @Sorter(sort = 590) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_2_END_HEADING_DEG = 180;

        // ---- INTAKE_ALLIANCE_POLLEN ----
        @Sorter(sort = 600) public static double INTAKE_ALLIANCE_POLLEN_X = 13;
        @Sorter(sort = 610) public static double INTAKE_ALLIANCE_POLLEN_Y = 78;
        @Sorter(sort = 620) public static double INTAKE_ALLIANCE_POLLEN_HEADING_DEG = 180;

        // ---- BOTTOM_ANGLE_SHOOT_1 ----
        @Sorter(sort = 630) public static double BOTTOM_ANGLE_SHOOT_1_X = 30;
        @Sorter(sort = 640) public static double BOTTOM_ANGLE_SHOOT_1_Y = 16;
        @Sorter(sort = 650) public static double BOTTOM_ANGLE_SHOOT_1_HEADING_DEG = 55;

        // ---- BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_START ----
        @Sorter(sort = 660) public static double BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_START_X = 30;
        @Sorter(sort = 670) public static double BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_START_Y = 16;
        @Sorter(sort = 680) public static double BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_START_HEADING_DEG = 105.3333;

        // ---- BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_END ----
        @Sorter(sort = 690) public static double BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_END_X = 30;
        @Sorter(sort = 700) public static double BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_END_Y = 16;
        @Sorter(sort = 710) public static double BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_END_HEADING_DEG = 55;

        // ---- GO_TO_LEFT_FLOWER ----
        @Sorter(sort = 720) public static double GO_TO_LEFT_FLOWER_X = 21;
        @Sorter(sort = 730) public static double GO_TO_LEFT_FLOWER_Y = 49;
        @Sorter(sort = 740) public static double GO_TO_LEFT_FLOWER_HEADING_DEG = 180;

        // ---- GO_TO_LEFT_FLOWER_SEGMENT_1_START ----
        @Sorter(sort = 750) public static double GO_TO_LEFT_FLOWER_SEGMENT_1_START_X = 21;
        @Sorter(sort = 760) public static double GO_TO_LEFT_FLOWER_SEGMENT_1_START_Y = 49;
        @Sorter(sort = 770) public static double GO_TO_LEFT_FLOWER_SEGMENT_1_START_HEADING_DEG = 55;

        // ---- GO_TO_LEFT_FLOWER_SEGMENT_1_END ----
        @Sorter(sort = 780) public static double GO_TO_LEFT_FLOWER_SEGMENT_1_END_X = 21;
        @Sorter(sort = 790) public static double GO_TO_LEFT_FLOWER_SEGMENT_1_END_Y = 49;
        @Sorter(sort = 800) public static double GO_TO_LEFT_FLOWER_SEGMENT_1_END_HEADING_DEG = 75;

        // ---- GO_TO_LEFT_FLOWER_SEGMENT_3_START ----
        @Sorter(sort = 810) public static double GO_TO_LEFT_FLOWER_SEGMENT_3_START_X = 21;
        @Sorter(sort = 820) public static double GO_TO_LEFT_FLOWER_SEGMENT_3_START_Y = 49;
        @Sorter(sort = 830) public static double GO_TO_LEFT_FLOWER_SEGMENT_3_START_HEADING_DEG = 105.2551;

        // ---- GO_TO_LEFT_FLOWER_SEGMENT_3_END ----
        @Sorter(sort = 840) public static double GO_TO_LEFT_FLOWER_SEGMENT_3_END_X = 21;
        @Sorter(sort = 850) public static double GO_TO_LEFT_FLOWER_SEGMENT_3_END_Y = 49;
        @Sorter(sort = 860) public static double GO_TO_LEFT_FLOWER_SEGMENT_3_END_HEADING_DEG = 180;

        // ---- INTAKE_LEFT_FLOWER ----
        @Sorter(sort = 870) public static double INTAKE_LEFT_FLOWER_X = 16.5;
        @Sorter(sort = 880) public static double INTAKE_LEFT_FLOWER_Y = 49;
        @Sorter(sort = 890) public static double INTAKE_LEFT_FLOWER_HEADING_DEG = 180;

        // ---- BOTTOM_ANGLE_SHOOT_2 ----
        @Sorter(sort = 900) public static double BOTTOM_ANGLE_SHOOT_2_X = 30;
        @Sorter(sort = 910) public static double BOTTOM_ANGLE_SHOOT_2_Y = 16;
        @Sorter(sort = 920) public static double BOTTOM_ANGLE_SHOOT_2_HEADING_DEG = 55;

        // ---- BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_START ----
        @Sorter(sort = 930) public static double BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_START_X = 30;
        @Sorter(sort = 940) public static double BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_START_Y = 16;
        @Sorter(sort = 950) public static double BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_START_HEADING_DEG = 180;

        // ---- BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_END ----
        @Sorter(sort = 960) public static double BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_END_X = 30;
        @Sorter(sort = 970) public static double BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_END_Y = 16;
        @Sorter(sort = 980) public static double BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_END_HEADING_DEG = 150;

        // ---- BOTTOM_ANGLE_SHOOT_2_SEGMENT_2_START ----
        @Sorter(sort = 990) public static double BOTTOM_ANGLE_SHOOT_2_SEGMENT_2_START_X = 30;
        @Sorter(sort = 1000) public static double BOTTOM_ANGLE_SHOOT_2_SEGMENT_2_START_Y = 16;
        @Sorter(sort = 1010) public static double BOTTOM_ANGLE_SHOOT_2_SEGMENT_2_START_HEADING_DEG = 150;

        // ---- BOTTOM_ANGLE_SHOOT_2_SEGMENT_2_END ----
        @Sorter(sort = 1020) public static double BOTTOM_ANGLE_SHOOT_2_SEGMENT_2_END_X = 30;
        @Sorter(sort = 1030) public static double BOTTOM_ANGLE_SHOOT_2_SEGMENT_2_END_Y = 16;
        @Sorter(sort = 1040) public static double BOTTOM_ANGLE_SHOOT_2_SEGMENT_2_END_HEADING_DEG = 55;

        // ---- PARK ----
        @Sorter(sort = 1050) public static double PARK_X = 14;
        @Sorter(sort = 1060) public static double PARK_Y = 91;
        @Sorter(sort = 1070) public static double PARK_HEADING_DEG = 102.0426;

        // ---- Heading splits along the paths ----
        @Sorter(sort = 1080) public static double TOP_ANGLE_SHOOT_1_SPLIT_1 = 0.7951;
        @Sorter(sort = 1090) public static double TOP_ANGLE_SHOOT_1_SPLIT_2 = 0.8976;
        @Sorter(sort = 1100) public static double TOP_ANGLE_SHOOT_2_SPLIT_1 = 0.3073;
        @Sorter(sort = 1110) public static double GO_TO_ALLIANCE_PICK_UP_ZONE_SPLIT_1 = 0.8664;
        @Sorter(sort = 1120) public static double BOTTOM_ANGLE_SHOOT_1_SPLIT_1 = 0.5;
        @Sorter(sort = 1130) public static double GO_TO_LEFT_FLOWER_SPLIT_1 = 0.2405;
        @Sorter(sort = 1140) public static double GO_TO_LEFT_FLOWER_SPLIT_2 = 0.75;
        @Sorter(sort = 1150) public static double BOTTOM_ANGLE_SHOOT_2_SPLIT_1 = 0.5;
    }

    /**
     * Timings for the "shoot balls" command in {@code SecondAuto} and {@code MainTeleOp}.
     */
    public static final class Auto {
        /** Longest time to wait for the flywheels to reach speed before shooting anyway. */
        // TODO(team): tune on the robot
        public static final double SPIN_UP_TIMEOUT_MS = 3000.0;

        /** Time given to the gate servo to finish opening before balls are fed. */
        // TODO(team): tune on the robot
        public static final double GATE_OPEN_WAIT_MS = 800.0;

        /** How long the intake and transfer run to feed every ball into the flywheels. */
        // TODO(team): tune on the robot (long enough for all balls to leave)
        public static final double FEED_TIME_MS = 1000.0;
    }

    /**
     * Poses the Gamepad 1 reset buttons set the Pedro follower (Pinpoint) pose to in Main
     * TeleOp. X and Y are inches, heading is degrees (0 = +X, counterclockwise positive).
     *
     * <p>Tunable from Panels (RobotConstants > ResetPoints), read every time a button is
     * pressed. Panels edits are NOT saved to this file and are lost when the Robot
     * Controller app restarts: when a value is right, copy it here.
     */
    @Configurable
    public static final class ResetPoints {
        // @Sorter sets the order Panels lists these in (lowest first).

        /** Gamepad 1 Share / Create. */
        @Sorter(sort = 0) public static double SHARE_X = 7.4;
        @Sorter(sort = 1) public static double SHARE_Y = 134;
        @Sorter(sort = 2) public static double SHARE_HEADING_DEG = 0.0;

        /** Gamepad 1 Menu (Start / Options). */
        @Sorter(sort = 10) public static double MENU_X = 11;
        @Sorter(sort = 11) public static double MENU_Y = 60;
        @Sorter(sort = 12) public static double MENU_HEADING_DEG = 0.0;

        /** The pose the Share / Create button resets to. */
        public static Pose sharePose() {
            return new Pose(SHARE_X, SHARE_Y, Math.toRadians(SHARE_HEADING_DEG));
        }

        /** The pose the Menu (Start / Options) button resets to. */
        public static Pose menuPose() {
            return new Pose(MENU_X, MENU_Y, Math.toRadians(MENU_HEADING_DEG));
        }
    }

    /**
     * Optional "drive here" pose used by TeleOp automation and autonomous
     * waypoints for Pedro Pathing.
     *
     * <p>Pedro reports position in inches and heading in radians (+X forward,
     * +Y left, counterclockwise positive). These defaults are placeholders so
     * the code compiles; they are not real field locations.
     */
    public static final class Field {
        // TODO(team): replace with measured field poses after localization is tuned
        public static final Pose HOME_POSE = new Pose(0.0, 0.0, Math.toRadians(0.0));
        public static final Pose START_POSE = new Pose(56, 8, Math.toRadians(90.0));
        public static final Pose OPPOSE_POSE = new Pose(65, 130, Math.toRadians(270.0));
        /** Shooting spot in the bottom half; Main TeleOp drives here with Gamepad 1 Square. */
        public static final Pose BOTTOM_SHOOT = new Pose(59, 12 , Math.toRadians(90.0));
        public static final Pose BOTTOM_ANGLE_SHOOT = new Pose(30, 16, Math.toRadians(55));
        public static final Pose TOP_ANGLE_SHOOT = new Pose(32, 128, Math.toRadians(304));
        public static final Pose PICKUP_POSE = new Pose(24.0, 0.0, Math.toRadians(0.0));
        public static final Pose SCORE_POSE = new Pose(24.0, 24.0, Math.toRadians(90.0));
        public static final Pose PARK_POSE = new Pose(48.0, 24.0, Math.toRadians(90.0));
    }

    /**
     * Path points for {@link TestAuto}, editable from Panels.
     *
     * <p>Units: X and Y are inches in the same Pedro Pathing field frame as the rest of the
     * code (origin at a field corner, both axes 0 to 144). HEADING is degrees (0 = facing
     * +X, counterclockwise positive). A control point only has X and Y: it shapes a Bezier
     * curve and has no heading.
     *
     * <p>{@link TestAuto} reads these while it waits for Play (every INIT loop) and once
     * more when Play is pressed, and builds all of its paths at that moment. So edit them
     * before pressing Play; a value changed after Play does not affect a run that is already
     * going. Editing the START values while waiting also moves the follower to the new start
     * pose.
     *
     * <p>Panels edits are NOT saved to this file and are lost when the Robot Controller app
     * restarts: when a point is right, copy the number here.
     *
     * <p>Route order: start -> shooting spot -> point2 (straight line) -> point3 (curve
     * via point3Control1 and point3Control2) -> point4 (curve via point4Control1 and
     * point4Control2) -> point5 -> back to point4 -> point3 (the point 4 curve driven
     * backwards) -> park. Point1, point2Control1 and point6 are not driven at the moment.
     */
    @Configurable
    public static final class TestAutoPoints {

        // @Sorter sets the order Panels lists these in (lowest first). Give every new value
        // one too, or it is listed at the bottom.

        // ---- Start pose (the pose the follower and the turret start from) ----
        @Sorter(sort = 0) public static double START_X = 56;
        @Sorter(sort = 1) public static double START_Y = 8;
        @Sorter(sort = 2) public static double START_HEADING_DEG = 90;

        // ---- Point 1: straight line from start ----
        @Sorter(sort = 10) public static double POINT1_X = 35;
        @Sorter(sort = 11) public static double POINT1_Y = 23;
        @Sorter(sort = 12) public static double POINT1_HEADING_DEG = 180;

        // ---- Point 2: curve from point 1, heading held at the point 2 heading ----
        @Sorter(sort = 20) public static double POINT2_X = 14;
        @Sorter(sort = 21) public static double POINT2_Y = 7;
        @Sorter(sort = 22) public static double POINT2_HEADING_DEG = 185;
        /** Bezier control point of the point 1 -> point 2 curve. */
        @Sorter(sort = 23) public static double POINT2_CONTROL1_X = 80;
        @Sorter(sort = 24) public static double POINT2_CONTROL1_Y = 15
                ;
        /**
         * Speed limit for the point 1 -> point 2 curve only, as a fraction of the robot's
         * top speed: 0.3 is 70% slower, 1 is no limit. Kept between 0.1 and 1.
         */
        @Sorter(sort = 25) public static double POINT2_SPEED = 0.5;

        // ---- Point 3: curve from point 2 (a shot is taken here) ----
        @Sorter(sort = 30) public static double POINT3_X = 65;
        @Sorter(sort = 31) public static double POINT3_Y = 127;
        @Sorter(sort = 32) public static double POINT3_HEADING_DEG = 270;
        /** First Bezier control point of the point 2 -> point 3 curve. */
        @Sorter(sort = 33) public static double POINT3_CONTROL1_X = 30;
        @Sorter(sort = 34) public static double POINT3_CONTROL1_Y = 110;
        /** Second Bezier control point of the point 2 -> point 3 curve. */
        @Sorter(sort = 35) public static double POINT3_CONTROL2_X = 31;
        @Sorter(sort = 36) public static double POINT3_CONTROL2_Y = 100;

        // ---- Point 4: curve from point 3; also the start of the point 4 -> point 3 return ----
        @Sorter(sort = 40) public static double POINT4_X = 37;
        @Sorter(sort = 41) public static double POINT4_Y = 49;
        @Sorter(sort = 42) public static double POINT4_HEADING_DEG = 180;
        /** First Bezier control point of the point 3 -> point 4 curve (last on the way back). */
        @Sorter(sort = 43) public static double POINT4_CONTROL1_X = 39;
        @Sorter(sort = 44) public static double POINT4_CONTROL1_Y = 100;
        /** Second Bezier control point of the point 3 -> point 4 curve (first on the way back). */
        @Sorter(sort = 45) public static double POINT4_CONTROL2_X = 24;
        @Sorter(sort = 46) public static double POINT4_CONTROL2_Y = 110;

        // ---- Point 5: straight line from point 4 and back ----
        @Sorter(sort = 50) public static double POINT5_X = 16.25;
        @Sorter(sort = 51) public static double POINT5_Y = 49;
        @Sorter(sort = 52) public static double POINT5_HEADING_DEG = 180;

        // ---- Point 6: straight line from point 3 ----
        @Sorter(sort = 60) public static double POINT6_X = 47.5;
        @Sorter(sort = 61) public static double POINT6_Y = 119.89;
        @Sorter(sort = 62) public static double POINT6_HEADING_DEG = 90;



        // ---- Park: final straight line from point 6 ----
        @Sorter(sort = 70) public static double PARK_X = 17;
        @Sorter(sort = 71) public static double PARK_Y = 94;
        @Sorter(sort = 72) public static double PARK_HEADING_DEG = 270;
    }

    /**
     * Path points for {@link TurretAuto}, editable from Panels. A separate set from
     * {@link TestAutoPoints}: editing one does not change the other auto. They start as a
     * copy of the {@link TestAuto} points.
     *
     * <p>Units: X and Y are inches in the same Pedro Pathing field frame as the rest of the
     * code (origin at a field corner, both axes 0 to 144). HEADING is degrees (0 = facing
     * +X, counterclockwise positive). A control point only has X and Y: it shapes a Bezier
     * curve and has no heading.
     *
     * <p>{@link TurretAuto} reads these while it waits for Play (every INIT loop) and once
     * more when Play is pressed, and builds all of its paths at that moment. So edit them
     * before pressing Play; a value changed after Play does not affect a run that is already
     * going. Editing the START values while waiting also moves the follower to the new start
     * pose.
     *
     * <p>Panels edits are NOT saved to this file and are lost when the Robot Controller app
     * restarts: when a point is right, copy the number here.
     *
     * <p>Route order: start -> shooting spot (fixed in {@code TurretAuto.java}) -> point1
     * (straight line) -> point2 (curve via point2Control1, slowed to POINT2_SPEED) -> point3
     * (curve via point3Control1 and point3Control2) -> point4 (curve via point4Control1 and
     * point4Control2) -> point5 -> back to point4 -> point3 (the point 4 curve driven
     * backwards) -> park. Point6 is not driven at the moment.
     */
    @Configurable
    public static final class TurretAutoPoints {

        // @Sorter sets the order Panels lists these in (lowest first). Give every new value
        // one too, or it is listed at the bottom.

        // ---- Start pose (the pose the follower and the turret start from) ----
        @Sorter(sort = 0) public static double START_X = 56;
        @Sorter(sort = 1) public static double START_Y = 8;
        @Sorter(sort = 2) public static double START_HEADING_DEG = 90;

        // ---- First shot only. Later shots use the shooter calculator ----
        /** Flywheel speed for the first shot. */
        @Sorter(sort = 5) public static double FIRST_SHOT_RPM = 1775;
        /** Flywheel P value for the first shot. */
        @Sorter(sort = 6) public static double FIRST_SHOT_P = 0.0318;

        @Sorter(sort = 5) public static double SECOND_SHOT_RPM = 1731;
        /** Flywheel P value for the first shot. */
        @Sorter(sort = 6) public static double SECOND_SHOT_P = 0.0318;

        // ---- Point 1: straight line from start ----
        @Sorter(sort = 10) public static double POINT1_X = 11;
        @Sorter(sort = 11) public static double POINT1_Y = 25;
        @Sorter(sort = 12) public static double POINT1_HEADING_DEG = 270;

        // ---- Point 2: curve from point 1, heading held at the point 2 heading ----
        @Sorter(sort = 20) public static double POINT2_X = 11;
        @Sorter(sort = 21) public static double POINT2_Y = 10;
        @Sorter(sort = 22) public static double POINT2_HEADING_DEG = 270;
        /** Bezier control point of the point 1 -> point 2 curve. */
        @Sorter(sort = 23) public static double POINT2_CONTROL1_X = 80;
        @Sorter(sort = 24) public static double POINT2_CONTROL1_Y = 15
                ;
        /**
         * Speed limit for the point 1 -> point 2 curve only, as a fraction of the robot's
         * top speed: 0.3 is 70% slower, 1 is no limit. Kept between 0.1 and 1.
         */
        @Sorter(sort = 25) public static double POINT2_SPEED = 0.5;

        // ---- Point 3: curve from point 2 (a shot is taken here) ----
        @Sorter(sort = 30) public static double POINT3_X = 59;
        @Sorter(sort = 31) public static double POINT3_Y = 127;
        @Sorter(sort = 32) public static double POINT3_HEADING_DEG = 270;
        /** First Bezier control point of the point 2 -> point 3 curve. */
        @Sorter(sort = 33) public static double POINT3_CONTROL1_X = 30;
        @Sorter(sort = 34) public static double POINT3_CONTROL1_Y = 110;
        /** Second Bezier control point of the point 2 -> point 3 curve. */
        @Sorter(sort = 35) public static double POINT3_CONTROL2_X = 31;
        @Sorter(sort = 36) public static double POINT3_CONTROL2_Y = 100;

        // ---- Point 4: curve from point 3; also the start of the point 4 -> point 3 return ----
        @Sorter(sort = 40) public static double POINT4_X = 37;
        @Sorter(sort = 41) public static double POINT4_Y = 49;
        @Sorter(sort = 42) public static double POINT4_HEADING_DEG = 180;
        /** First Bezier control point of the point 3 -> point 4 curve (last on the way back). */
        @Sorter(sort = 43) public static double POINT4_CONTROL1_X = 39;
        @Sorter(sort = 44) public static double POINT4_CONTROL1_Y = 100;
        /** Second Bezier control point of the point 3 -> point 4 curve (first on the way back). */
        @Sorter(sort = 45) public static double POINT4_CONTROL2_X = 24;
        @Sorter(sort = 46) public static double POINT4_CONTROL2_Y = 110;

        // ---- Point 5: straight line from point 4 and back ----
        @Sorter(sort = 50) public static double POINT5_X = 16.5;
        @Sorter(sort = 51) public static double POINT5_Y = 49;
        @Sorter(sort = 52) public static double POINT5_HEADING_DEG = 180;

        // ---- Point 6: straight line from point 3 ----
        @Sorter(sort = 60) public static double POINT6_X = 52;
        @Sorter(sort = 61) public static double POINT6_Y = 127;
        @Sorter(sort = 62) public static double POINT6_HEADING_DEG = 90;



        // ---- Park: final straight line from point 6 ----
        @Sorter(sort = 70) public static double PARK_X = 17;
        @Sorter(sort = 71) public static double PARK_Y = 94;
        @Sorter(sort = 72) public static double PARK_HEADING_DEG = 270;
    }

    /**
     * Path points and first-shot values for {@link CircuitAuto}, editable from Panels
     * (RobotConstants > CircuitAutoPoints). A separate set from {@link TurretAutoPoints}:
     * editing one does not change the other auto. They start as a copy of the
     * {@link TurretAuto} values.
     *
     * <p>Units: X and Y are inches in the same Pedro Pathing field frame as the rest of the
     * code (origin at a field corner, both axes 0 to 144). HEADING is degrees (0 = facing
     * +X, counterclockwise positive). A control point only has X and Y: it shapes a Bezier
     * curve and has no heading.
     *
     * <p>{@link CircuitAuto} reads these while it waits for Play (every INIT loop) and once
     * more when Play is pressed, and builds all of its paths at that moment. So edit them
     * before pressing Play; a value changed after Play does not affect a run that is already
     * going. Editing the START values while waiting also moves the follower to the new start
     * pose.
     *
     * <p>Panels edits are NOT saved to this file and are lost when the Robot Controller app
     * restarts: when a value is right, copy the number here.
     *
     * <p>The order the points are driven in is set by {@code autoRoutine()} in
     * {@code CircuitAuto.java}.
     */
    @Configurable
    public static final class CircuitAutoPoints {

        // @Sorter sets the order Panels lists these in (lowest first). Give every new value
        // one too, or it is listed at the bottom.

        // ---- Start pose (the pose the follower and the turret start from) ----
        @Sorter(sort = 0) public static double START_X = 59;
        @Sorter(sort = 1) public static double START_Y = 8;
        @Sorter(sort = 2) public static double START_HEADING_DEG = 90;

        // ---- First shot only. Later shots use the shooter calculator ----
        /** Flywheel speed for the first shot. */
        @Sorter(sort = 5) public static double FIRST_SHOT_RPM = 1642;
        /** Flywheel P value for the first shot. */
        @Sorter(sort = 6) public static double FIRST_SHOT_P = 0.0245;

        @Sorter(sort = 5) public static double SECOND_SHOT_RPM = 1600;
        /** Flywheel P value for the first shot. */
        @Sorter(sort = 6) public static double SECOND_SHOT_P = 0.025;

        // ---- Point 1: straight line from start ----
        @Sorter(sort = 10) public static double POINT1_X = 11;
        @Sorter(sort = 11) public static double POINT1_Y = 25;
        @Sorter(sort = 12) public static double POINT1_HEADING_DEG = 270;

        // ---- Point 2: curve from point 1, heading held at the point 2 heading ----
        @Sorter(sort = 20) public static double POINT2_X = 11;
        @Sorter(sort = 21) public static double POINT2_Y = 10;
        @Sorter(sort = 22) public static double POINT2_HEADING_DEG = 270;
        /** Bezier control point of the point 1 -> point 2 curve. */
        @Sorter(sort = 23) public static double POINT2_CONTROL1_X = 40;
        @Sorter(sort = 24) public static double POINT2_CONTROL1_Y = 15
                ;
        /**
         * Speed limit for the point 1 -> point 2 curve only, as a fraction of the robot's
         * top speed: 0.3 is 70% slower, 1 is no limit. Kept between 0.1 and 1.
         */
        @Sorter(sort = 25) public static double POINT2_SPEED = 0.5;

        // ---- Point 3: curve from point 2 (a shot is taken here) ----
        @Sorter(sort = 30) public static double POINT3_X = 60;
        @Sorter(sort = 31) public static double POINT3_Y = 126;
        @Sorter(sort = 32) public static double POINT3_HEADING_DEG = 270;
        /** First Bezier control point of the point 2 -> point 3 curve. */
        @Sorter(sort = 33) public static double POINT3_CONTROL1_X = 30;
        @Sorter(sort = 34) public static double POINT3_CONTROL1_Y = 110;
        /** Second Bezier control point of the point 2 -> point 3 curve. */
        @Sorter(sort = 35) public static double POINT3_CONTROL2_X = 31;
        @Sorter(sort = 36) public static double POINT3_CONTROL2_Y = 100;

        // ---- Point 4: curve from point 3; also the start of the point 4 -> point 3 return ----
        @Sorter(sort = 40) public static double POINT4_X = 30;
        @Sorter(sort = 41) public static double POINT4_Y = 49;
        @Sorter(sort = 42) public static double POINT4_HEADING_DEG = 180;
        /** First Bezier control point of the point 3 -> point 4 curve (last on the way back). */
        @Sorter(sort = 43) public static double POINT4_CONTROL1_X = 39;
        @Sorter(sort = 44) public static double POINT4_CONTROL1_Y = 100;
        /** Second Bezier control point of the point 3 -> point 4 curve (first on the way back). */
        @Sorter(sort = 45) public static double POINT4_CONTROL2_X = 24;
        @Sorter(sort = 46) public static double POINT4_CONTROL2_Y = 110;

        // ---- Point 5: straight line from point 4 and back ----
        @Sorter(sort = 50) public static double POINT5_X = 17;
        @Sorter(sort = 51) public static double POINT5_Y = 49;
        @Sorter(sort = 52) public static double POINT5_HEADING_DEG = 180;

        // ---- Point 6: straight line from point 3 ----
        @Sorter(sort = 60) public static double POINT6_X = 54.5;
        @Sorter(sort = 61) public static double POINT6_Y = 127;
        @Sorter(sort = 62) public static double POINT6_HEADING_DEG = 90;



        // ---- Park: final straight line from point 6 ----
        @Sorter(sort = 70) public static double PARK_X = 11;
        @Sorter(sort = 71) public static double PARK_Y = 90;
        @Sorter(sort = 72) public static double PARK_HEADING_DEG = 90;
    }

    /**
     * Every tunable value of {@link Auto2TipTurret} ("2_TIP_TURRET_AUTO"), editable in Panels
     * (Auto2TipTurretConfig).
     *
     * <p>The values are read when the auto is waiting for Play and again when Play is pressed, so
     * change them BEFORE pressing Play; a value changed after Play does not affect a run that is
     * already going. Editing the START values while waiting also moves the follower to the new
     * start pose.
     *
     * <p>Panels edits are NOT saved to this file and are lost when the Robot Controller app
     * restarts: when a value is right, copy the number here.
     *
     * <p>Route: start (shoot) -> point1 (curve) -> point2 (corner) -> point3 (curve, shoot; the
     * TOP_ANGLE_SHOOT spot) ->
     * point4 (curve) -> point5 (line, shoot) -> point6 (line back) -> point7 (curve) -> point8
     * (wall) -> point9 (line back) -> point10 (curve, shoot). A control point is the Bezier
     * control of the curve that ends at the point of the same number.
     */
    @Configurable
    public static final class Auto2TipTurretConfig {


        // @Sorter sets the order Panels lists these in (lowest first).

        // ---- Start pose (the first shot is taken here) ----
        @Sorter(sort = 0) public static double START_X = 59;
        @Sorter(sort = 1) public static double START_Y = 8;
        @Sorter(sort = 2) public static double START_HEADING_DEG = 90;

        // ---- First shot (at the start). Every shot spot has its own RPM and P, below ----
        /** Flywheel speed for the first shot. */
        @Sorter(sort = 5) public static double FIRST_SHOT_RPM = 1775;
        /** Flywheel P value for the first shot. */
        @Sorter(sort = 6) public static double FIRST_SHOT_P = 0.0318;

        // ---- Wait at the start before the first shot ----
        /** Wait at the start position before the first shot. */
        @Sorter(sort = 7) public static double WAIT_BEFORE_FIRST_SHOT_MS = 500;

        // ---- Point 1: curve from the start ----
        @Sorter(sort = 10) public static double POINT1_X = 11;
        @Sorter(sort = 11) public static double POINT1_Y = 15;
        @Sorter(sort = 12) public static double POINT1_HEADING_DEG = 270;
        @Sorter(sort = 13) public static double POINT1_CONTROL1_X = 39.8272;
        @Sorter(sort = 14) public static double POINT1_CONTROL1_Y = 34.7449;

        // ---- Point 2: line from point 1, the corner pick-up ----
        @Sorter(sort = 20) public static double POINT2_X = 11;
        @Sorter(sort = 21) public static double POINT2_Y = 11;
        @Sorter(sort = 22) public static double POINT2_HEADING_DEG = 270;

        // ---- Point 3: curve from point 2 (shoot here) ----
        // Starts as Field.TOP_ANGLE_SHOOT (the TeleOp Dpad Left shooting spot): changing that
        // pose in this file moves point 3 with it. A Panels edit here moves only point 3.
        @Sorter(sort = 30) public static double POINT3_X = Field.TOP_ANGLE_SHOOT.x();
        @Sorter(sort = 31) public static double POINT3_Y = Field.TOP_ANGLE_SHOOT.y();
        @Sorter(sort = 32) public static double POINT3_HEADING_DEG =
                headingDegrees(Field.TOP_ANGLE_SHOOT);
        @Sorter(sort = 33) public static double POINT3_CONTROL1_X = 41.8772;
        @Sorter(sort = 34) public static double POINT3_CONTROL1_Y = 65;
        /** Flywheel speed for the shot at point 3. */
        @Sorter(sort = 35) public static double POINT3_SHOT_RPM = 1775;
        /** Flywheel P value for the shot at point 3. */
        @Sorter(sort = 36) public static double POINT3_SHOT_P = 0.032;

        // ---- Point 4: curve from point 3 (flower ramp down, intake and transfer running) ----
        @Sorter(sort = 40) public static double POINT4_X = 52;
        @Sorter(sort = 41) public static double POINT4_Y = 117;
        @Sorter(sort = 42) public static double POINT4_HEADING_DEG = 90;
        @Sorter(sort = 43) public static double POINT4_CONTROL1_X = 37.5;
        @Sorter(sort = 44) public static double POINT4_CONTROL1_Y = 84;

        // ---- Point 5: line from point 4 (shoot here) ----
        @Sorter(sort = 50) public static double POINT5_X = 52;
        @Sorter(sort = 51) public static double POINT5_Y = 128;
        @Sorter(sort = 52) public static double POINT5_HEADING_DEG = 90;
        /** Flywheel speed for the shot at point 5. */
        @Sorter(sort = 53) public static double POINT5_SHOT_RPM = 1650;
        /** Flywheel P value for the shot at point 5. */
        @Sorter(sort = 54) public static double POINT5_SHOT_P = 0.0265;

        // ---- Point 6: line back from point 5 ----
        @Sorter(sort = 60) public static double POINT6_X = 52;
        @Sorter(sort = 61) public static double POINT6_Y = 117;
        @Sorter(sort = 62) public static double POINT6_HEADING_DEG = 90;

        // ---- Point 7: curve from point 6 (flower ramp down, intake and transfer start here) ----
        @Sorter(sort = 70) public static double POINT7_X = 25;
        @Sorter(sort = 71) public static double POINT7_Y = 49;
        @Sorter(sort = 72) public static double POINT7_HEADING_DEG = 180;
        @Sorter(sort = 73) public static double POINT7_CONTROL1_X = 16;
        @Sorter(sort = 74) public static double POINT7_CONTROL1_Y = 96;

        // ---- Point 8: line from point 7, the wall pick-up ----
        @Sorter(sort = 80) public static double POINT8_X = 16.5;
        @Sorter(sort = 81) public static double POINT8_Y = 49;
        @Sorter(sort = 82) public static double POINT8_HEADING_DEG = 180;

        // ---- Point 9: line back from point 8 ----
        @Sorter(sort = 90) public static double POINT9_X = 25;
        @Sorter(sort = 91) public static double POINT9_Y = 49;
        @Sorter(sort = 92) public static double POINT9_HEADING_DEG = 180;

        // ---- Point 10: curve from point 9 (flower ramp down, shoot here) ----
        @Sorter(sort = 100) public static double POINT10_X = 11;
        @Sorter(sort = 101) public static double POINT10_Y = 129;
        @Sorter(sort = 102) public static double POINT10_HEADING_DEG = 270;
        @Sorter(sort = 103) public static double POINT10_CONTROL1_X = 52;
        @Sorter(sort = 104) public static double POINT10_CONTROL1_Y = 106;
        /** Flywheel speed for the shot at point 10. */
        @Sorter(sort = 105) public static double POINT10_SHOT_RPM = 1781;
        /** Flywheel P value for the shot at point 10. */
        @Sorter(sort = 106) public static double POINT10_SHOT_P = 0.032;

        // ---- Waits (same values as 2_Tip_Auto) ----
        /** Wait after the intake and transfer start, before driving on. */
        @Sorter(sort = 110) public static double WAIT_AFTER_INTAKE_START_MS = 750;
        /** Wait after the intake and transfer stop, before a shot. */
        @Sorter(sort = 111) public static double WAIT_AFTER_INTAKE_STOP_MS = 500;
        /** Wait at point 8 (the wall) so the balls are taken in. */
        @Sorter(sort = 112) public static double WAIT_AT_WALL_MS = 1500;
        /** At point 5: how long the gate is open and the intake and transfer feed the balls. */
        @Sorter(sort = 113) public static double POINT5_FEED_TIME_MS = 2000;

        /** @return the heading of {@code pose} in degrees, 0 to 360, without rounding noise */
        private static double headingDegrees(Pose pose) {
            double degrees = Math.toDegrees(pose.heading()) % 360.0;
            if (degrees < 0.0) {
                degrees += 360.0;
            }
            return Math.round(degrees * 1000.0) / 1000.0;
        }
    }

    // ===== Brought in from master: used by MainAutonomous / SampleAuto / ShooterSubsystem =====

    /**
     * Two-position servo (claw, hood, flap, etc.).
     *
     * <p>Servo positions are unitless in {@code [0.0, 1.0]}. 0.0 and 1.0
     * are the mechanical ends of travel; measure the two poses you actually
     * want and put them here.
     */
    public static final class Servo {
        public static final String NAME = "servo";

        /**
         * First pose. Used at init so the mechanism starts in a known place.
         */
        // TODO(team): measure this on the robot
        public static final double POSITION_A = 0.0;

        /**
         * Second pose.
         */
        // TODO(team): measure this on the robot
        public static final double POSITION_B = 1.0;
    }

    /**
     * Named field waypoints / poses used by Pedro Pathing in Auto and TeleOp.
     *
     * <p>Pedro's {@link Pose} uses inches for {@code x} and {@code y}, and
     * radians for {@code heading} (+X forward, +Y left, counterclockwise
     * positive). Use {@link Math#toRadians(double)} so angles are easy to read.
     */
    public static final class PedroPoints {
        // TODO(team): replace these placeholder poses with measured field locations
        public static final Pose START = new Pose(56.0, 8.0, Math.toRadians(0.0));
        public static final Pose HOME = new Pose(0.0, 0.0, Math.toRadians(0.0));
        public static final Pose SCORE = new Pose(24.0, 24.0, Math.toRadians(90.0));
        public static final Pose PARK = new Pose(5.0, 100.0, Math.toRadians(90.0));
    }

    /**
     * Hive (goal) positions and the heading lock that aims the chassis at them.
     *
     * <p>Pedro field coordinates: inches, +X forward, +Y left. There is one
     * hive on each side of the field. When the robot's Y is at or above
     * {@link #FIELD_MIDLINE_Y_INCHES} it aims at the left hive, otherwise the
     * right hive.
     */
    public static final class Hive {
        // TODO(team): measure both hive centers in Pedro coordinates
        public static final double LEFT_HIVE_X_INCHES = 132.0;
        public static final double LEFT_HIVE_Y_INCHES = 132.0;
        public static final double RIGHT_HIVE_X_INCHES = 132.0;
        public static final double RIGHT_HIVE_Y_INCHES = 12.0;

        /**
         * Y value that splits the field into the left and right halves.
         */
        // TODO(team): set to the real midline (72 on a 0-144 field)
        public static final double FIELD_MIDLINE_Y_INCHES = 72.0;

        /**
         * Added to the robot-to-hive angle. 0 if the shooter fires out the
         * front of the robot, {@code Math.PI} if it fires out the back.
         */
        public static final double SHOOTER_HEADING_OFFSET_RADIANS = 0.0;

        /**
         * Turn power per radian of heading error while aiming.
         *
         * <p>If the robot spins away from the hive instead of toward it, make
         * this negative.
         */
        // TODO(team): tune; raise until it snaps on, lower if it oscillates
        public static final double AIM_KP = 1.2;

        /**
         * Damping on the heading lock. Raise a little if the robot overshoots
         * and wobbles around the hive; leave at 0 if it settles cleanly.
         */
        // TODO(team): tune after AIM_KP
        public static final double AIM_KD = 0.0;

        /**
         * Most turn power the heading lock may command, in {@code [0, 1]}.
         */
        public static final double AIM_MAX_TURN = 0.7;

        /**
         * Heading error under which the robot counts as aimed.
         */
        public static final double AIM_TOLERANCE_RADIANS = Math.toRadians(2.0);
    }

    /**
     * Flywheel shooter that picks its speed from the distance to the hive.
     */
    public static final class Shooter {
        public static final String MOTOR = "shooter";

        /**
         * Encoder ticks per output revolution. 28 is a bare goBILDA/REV
         * motor; multiply by the gear ratio if there is a gearbox.
         */
        // TODO(team): set for the real shooter motor
        public static final double TICKS_PER_REV = 28.0;

        /**
         * Distance-to-RPM table. Distances are inches from robot center to
         * hive center, ascending. RPM is linearly interpolated between rows
         * and clamped at both ends.
         *
         * <p>The first row is the base shot: robot against the wall,
         * perpendicular to the hive, at 3800 RPM.
         *
         * <p>To tune: park at each distance, adjust that row's RPM until shots
         * land, then add rows where shots miss in between.
         */
        // TODO(team): replace 24.0 with the "Hive distance (in)" telemetry
        //  reading while parked at the wall spot, then tune the farther rows
        public static final double[] DISTANCES_INCHES = {24.0, 48.0, 72.0, 96.0, 120.0};
        public static final double[] RPMS = {3800.0, 4100.0, 4400.0, 4700.0, 5000.0};

        /**
         * How close actual RPM must be to target to count as ready to shoot.
         */
        public static final double RPM_TOLERANCE = 100.0;

        /**
         * Flywheel speed autonomous uses for every shot via
         * {@code ShooterSubsystem.spinUp()}.
         */
        // TODO(team): tune for the autonomous shooting positions
        public static final double AUTO_RPM = 3800.0;

        /**
         * Longest autonomous waits for the flywheel to reach speed before
         * firing anyway.
         */
        // TODO(team): tune on the robot
        public static final double SPINUP_SECONDS = 1.5;

        /**
         * How long autonomous keeps the feed open so every ball on board
         * fires.
         */
        // TODO(team): tune on the robot
        public static final double SHOOT_SECONDS = 2.0;
    }
}
