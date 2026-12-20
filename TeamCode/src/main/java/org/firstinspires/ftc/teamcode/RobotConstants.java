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
         * Scale applied to stick input while slow mode is held.
         *
         * <p>0.3 means 30% of normal speed, which is slow enough for scoring
         * alignment without making the robot feel stalled.
         */
        // TODO(team): tune after first driver practice
        public static double SLOW_MODE_MULTIPLIER = 0.30;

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
        public static double TRANSFER_TARGET_RPM = 1420;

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
        public static double SHOOTER_CALCULATOR_KP = 0.0245;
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

        /**
         * Where shots start, measured from the robot center (robot-frame inches, +X forward,
         * +Y left). {@link ShooterRPMTable} moves the robot pose by this before measuring the
         * distance to the hive. Same values the turret pivot offset had.
         */
        public static double SHOT_ORIGIN_OFFSET_X_INCHES = -4.37;
        public static double SHOT_ORIGIN_OFFSET_Y_INCHES = 0.0;
    }

    /**
     * Gamepad 1 Triangle in Main TeleOp: the chassis turns to face the hive (see
     * {@link ChassisAligner}). It points the robot's center at the hive, using the hive
     * coordinates and side switch below.
     *
     * <p>Tunable from Panels (RobotConstants > ChassisAlign). Panels edits are NOT saved
     * to this file and are lost when the Robot Controller app restarts: when a value is
     * right, copy it here.
     */
    @Configurable
    public static final class ChassisAlign {
        /**
         * The two hive sides in Pedro Pathing inches. The chassis aims at the TOP side when
         * the robot is above SIDE_SWITCH_Y_INCHES and at the BOTTOM side when it is below.
         *
         * <p>Frame: the same one as {@link Field#START_POSE} and the autonomous paths, with
         * the origin at a field corner and both axes running 0 to 144 inches (NOT the
         * center-origin -72 to 72 frame).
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
     * Optional flywheel RPM and Kp (P value, volts per RPM of error, both wheels) for each
     * shooting spot Main TeleOp drives to. An RPM of 0 uses {@link ShooterRPMTable}, like
     * everywhere else. A positive RPM replaces the table after that spot's button, until the robot is farther than
     * {@link #RELEASE_DISTANCE_INCHES} from that spot and no longer driving to it.
     * {@code ShooterRPMTable.TUNING_MODE} overrides them.
     *
     * <p>A Kp of 0 uses the Kp values in {@link OuttakeControllerConfig}.
     *
     * <p>Tunable from Panels (RobotConstants > ShotSpots). Panels edits are NOT saved
     * to this file and are lost when the Robot Controller app restarts: when a value is
     * right, copy it here.
     */
    @Configurable
    public static final class ShotSpots {
        // All 0: the measured ShooterRPMTable is used. Set a value only to override it.

        /** Gamepad 1 Dpad Right: {@link Field#BOTTOM_ANGLE_SHOOT}. */
        public static double BOTTOM_ANGLE_SHOOT_RPM = ShooterSettings.DPAD_RIGHT_RPM;
        public static double BOTTOM_ANGLE_SHOOT_KP = ShooterSettings.DPAD_RIGHT_P;

        /** Gamepad 1 Dpad Left: {@link Field#TOP_ANGLE_SHOOT}. */
        public static double TOP_ANGLE_SHOOT_RPM = ShooterSettings.DPAD_LEFT_RPM;
        public static double TOP_ANGLE_SHOOT_KP = ShooterSettings.DPAD_LEFT_P;

        /** Gamepad 1 Square: {@link Field#BOTTOM_SHOOT}. */
        public static double BOTTOM_SHOOT_RPM = ShooterSettings.SQUARE_RPM;
        public static double BOTTOM_SHOOT_KP = ShooterSettings.SQUARE_P;

        /** Gamepad 1 Circle: {@link Field#OPPOSE_POSE}. */
        public static double OPPOSE_POSE_RPM = ShooterSettings.CIRCLE_RPM;
        public static double OPPOSE_POSE_KP = ShooterSettings.CIRCLE_P;

        /** How far (inches) from the spot the robot can be and still use its RPM and Kp. */
        public static double RELEASE_DISTANCE_INCHES = 5.0;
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
         * First pose. Used at init so the mechanism starts in a known place.
         */
        // TODO(team): measure this on the robot
        public static double POSITION_A = 1;

        /**
         * Second pose.
         */
        // TODO(team): measure this on the robot
        public static double POSITION_B = .5;

        /** Third pose. {@link TestAuto} moves here before it collects. */
        // TODO(team): measure this on the robot
        public static double POSITION_C = .5;
        public static double POSITION_D = .5;

        /**
         * The flower twitch moves between this and {@link #POSITION_B}
         * ({@link MainTeleOp} while Gamepad 1 R2 is held). Must differ from POSITION_B
         * or the servo does not move.
         */
        // TODO(team): check this on the robot
        public static double TWITCH_POSITION = .50;

        /** Time the twitch holds each of the two poses before switching, milliseconds. */
        // TODO(team): tune on the robot
        public static double TWITCH_INTERVAL_MS = 500;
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
        public static final Pose OPPOSE_POSE = new Pose(65, 131, Math.toRadians(270.0));
        /** Spot in the bottom half; Main TeleOp drives here with Gamepad 1 Square. */
        public static final Pose BOTTOM_SHOOT = new Pose(58, 14, Math.toRadians(90.0));
        public static final Pose BOTTOM_ANGLE_SHOOT = new Pose(30, 16, Math.toRadians(55));
        public static final Pose TOP_ANGLE_SHOOT = new Pose(32, 128, Math.toRadians(295));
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
     * <p>Route order: start -> first spot -> point2 (straight line) -> point3 (curve
     * via point3Control1 and point3Control2) -> point4 (curve via point4Control1 and
     * point4Control2) -> point5 -> back to point4 -> point3 (the point 4 curve driven
     * backwards) -> park. Point1, point2Control1 and point6 are not driven at the moment.
     */
    @Configurable
    public static final class TestAutoPoints {

        // @Sorter sets the order Panels lists these in (lowest first). Give every new value
        // one too, or it is listed at the bottom.

        // ---- Start pose (the pose the follower starts from) ----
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

        // ---- Point 3: curve from point 2 ----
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
        @Sorter(sort = 50) public static double POINT5_X = 16.5;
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
     * Path points for {@link CircuitAuto}, editable from Panels
     * (RobotConstants > CircuitAutoPoints). A separate set from {@link TestAutoPoints}:
     * editing one does not change the other auto.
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

        // ---- Start pose (the pose the follower starts from) ----
        @Sorter(sort = 0) public static double START_X = 59;
        @Sorter(sort = 1) public static double START_Y = 8;
        @Sorter(sort = 2) public static double START_HEADING_DEG = 90;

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

        // ---- Point 3: curve from point 2 ----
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
}
