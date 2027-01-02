package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.outtake.ShooterSettings;

public final class RobotConstants {
    private RobotConstants() {
    }

    public static final class OpModeGroups {
        public static final String TELEOP = "TeleOp";
        public static final String TEST = "Test";
    }

    public static final class OpModeNames {
        public static final String MAIN_TELEOP = "Main TeleOp";

        public static final String SOLO_TELEOP = "Solo TeleOp";

        public static final String SHOOTER_TUNING_TELEOP = "Shooter Table Tuning";

        public static final String TELEOP_AFTER_AUTO = MAIN_TELEOP;

        public static final String AUTO_BOTTOM = "AutoPath Bottom";
    }

    @Configurable
    public static final class Drive {
        public static final String FRONT_LEFT = "left_front";
        public static final String FRONT_RIGHT = "right_front";
        public static final String BACK_LEFT = "left_back";
        public static final String BACK_RIGHT = "right_back";

        public static double DEFAULT_SPEED_MULTIPLIER = 1.00;
        public static double SPEED_STEP = 0.10;
        public static double MIN_SPEED_MULTIPLIER = 0.20;
        public static double MAX_SPEED_MULTIPLIER = 1.00;

        public static double AUTOMATION_CANCEL_DEADZONE = 0.15;

        /**
         * True: while a shot runs (Gamepad 2 R1, or the gate held open with L2) and all three
         * drive sticks are centred, the robot holds the place and heading it has with Pedro's
         * follower, so a push does not spoil the shot. Any stick past
         * {@link #AUTOMATION_CANCEL_DEADZONE} gives the drive back at once, and the robot is
         * held again where it then is once the sticks are let go. It does not take over while
         * the robot drives to a spot or aligns to the hive. False: the robot is not held.
         */
        public static boolean HOLD_WHILE_SHOOTING = true;
        /**
         * The hold only starts once the robot is slower than this, so a robot that is still
         * rolling when the shot starts is not pulled back to where it was. Inches per second.
         */
        public static double SHOT_HOLD_MAX_SPEED_IN_PER_S = 4.0;
        /** The same for turning, in degrees per second. */
        public static double SHOT_HOLD_MAX_TURN_DEG_PER_S = 20.0;
    }

    /**
     * The driving screen of Main TeleOp and Solo TeleOp: what the Driver Station shows after
     * Play.
     */
    @Configurable
    public static final class DriverScreen {
        /**
         * False: only the short driver screen (SHOT, INTAKE, TIME LEFT, DRIVE, WARNINGS).
         * True: every tuning line is shown below it as well (turret, Limelight, tables,
         * flywheels, loop time). The tuning lines also show by themselves while a tuning mode
         * is on (ShooterRPMTable.TUNING_MODE or the TurretAngleTable tuning mode), and always
         * in Shooter Table Tuning.
         */
        public static boolean SHOW_TUNING_LINES = false;
        /**
         * Length of the driver-controlled period in seconds, for the TIME LEFT line. It counts
         * down from Play on the Driver Station. 0 shows the time since Play instead.
         */
        public static double MATCH_SECONDS = 120.0;
    }

    @Configurable
    public static final class Intake {
        public static final String MOTOR = "intake";
        public static final String TRANSFER_MOTOR = "transfer";

        public static double TRANSFER_TICKS_PER_REV = 28.0;

        public static double TRANSFER_TARGET_RPM = 1420;

        public static double TRANSFER_KP = 65.0;
        public static double TRANSFER_KI = 0.0;
        public static double TRANSFER_KD = 0.0;
        public static double TRANSFER_KF = 10.0;

        public static double INTAKE_POWER = 1;

        public static double OUTTAKE_POWER = -0.80;

        public static double TRIGGER_DEADZONE = 0.15;

        public static boolean FULL_BUZZ_ENABLED = true;

        public static boolean FULL_LOCK_ENABLED = false;

        public static int FULL_BALL_COUNT = 4;

        public static double BALL_RISE_AMPS = 0.35;

        public static double BALL_MIN_MS = 40;

        public static double BALL_GAP_MS = 200;

        public static double BALL_STUCK_MS = 700;

        public static double BALL_STARTUP_IGNORE_MS = 300;

        public static boolean BALL_BUZZ_EACH = true;

        public static double FULL_CURRENT_AMPS = 2.55;

        public static double FULL_HOLD_MS = 300;

        public static double FULL_STARTUP_IGNORE_MS = 850;

        public static boolean FULL_VOLTAGE_COMPENSATION = true;

        public static double FULL_REFERENCE_VOLTS = 12.9;
    }

    @Configurable
    public static final class Outtake {
        public static final String LEFT_MOTOR = "outtake_left";
        public static final String RIGHT_MOTOR = "outtake_right";

        public static double TICKS_PER_REV = 28.0;

        public static double TARGET_RPM = ShooterSettings.BACKUP_RPM;
        public static double SECONDARY_TARGET_RPM = ShooterSettings.SECOND_TUNING_RPM;
        public static double RPM_TOLERANCE = ShooterSettings.RPM_TOLERANCE;

        public static boolean USE_SHOOTER_CALCULATOR = false;
        public static double SHOOTER_CALCULATOR_KP = 0.0265;
        public static double FLYWHEEL_DIAMETER_INCHES = 2.834645669;
        public static double SHOT_EFFICIENCY = 1.0;

        public static final String GATE_SERVO = "outtake_gate";
        public static double GATE_CLOSED_POSITION = .59;
        public static double GATE_OPEN_POSITION = .72;
    }

    @Configurable
    public static final class Turret {
        public static final String SERVO_LEFT = "turretServoLeft";
        public static final String SERVO_RIGHT = "turretServoRight";

        public static final String ENCODER_PORT = Drive.FRONT_RIGHT;

        public static final double ENCODER_TICKS_PER_REV = 8192.0;

        public static final double GEAR_RATIO = 2.75;

        public static double ENCODER_TO_TURRET_RATIO = ENCODER_TICKS_PER_REV / 22582.4;

        public static boolean ENCODER_REVERSED = true;

        public static boolean SERVO_LEFT_REVERSED = true;
        public static boolean SERVO_RIGHT_REVERSED = true;

        public static double JOG_POWER = 0.14;

        public static double DIRECTION_MONITOR_MIN_POWER = 0.30;

        public static double RUNAWAY_DEGREES = 10.0;

        public static double DIRECTION_MONITOR_COAST_SECONDS = 0.3;

        public static int ANTIPODE_CHATTER_REVERSALS = 4;

        public static double ANTIPODE_CHATTER_SECONDS = 1.0;

        public static int MAX_AUTO_FLIPS = 2;

        public static double ENCODER_STALL_MIN_POWER = 0.30;

        public static double ENCODER_STALL_SECONDS = 0.5;

        public static double ENCODER_STALL_SLOW_SECONDS = 1.0;

        public static int ENCODER_STALL_MIN_TICKS = 30;

        public static final double SERVO_FREE_SPEED_RPM = 230.0;

        public static double RAD_PER_SEC_AT_FULL_POWER =
                SERVO_FREE_SPEED_RPM * 2.0 * Math.PI / 60.0 / GEAR_RATIO;

        public static final double SERVO_DEADBAND_POWER = 0.08;

        public static double AIM_WAIT_TIMEOUT_MS = 750.0;

        public static double OFFSET_X_INCHES = -4.37;
        public static double OFFSET_Y_INCHES = 0.0;

        public static double TOP_TARGET_X_INCHES = 59.25;
        public static double TOP_TARGET_Y_INCHES = 91;
        public static double BOTTOM_TARGET_X_INCHES = 59.25;
        public static double BOTTOM_TARGET_Y_INCHES = 53;

        public static double SIDE_SWITCH_Y_INCHES = 72.0;

        public static double SIDE_HYSTERESIS_INCHES = 3.0;

        public static double HOME_ANGLE_DEGREES = 0.0;

        public static double START_ANGLE_DEGREES = 90.0;

        public static boolean HOLD_START_ANGLE = false;

        public static boolean USE_SOFT_LIMITS = false;

        public static double MIN_ANGLE_DEGREES = -180.0;
        public static double MAX_ANGLE_DEGREES = 180.0;

        public static double MAX_POWER = 1;

        // ---- Aiming (see TurretAimController). The turret measures the servo gain and the
        // start power on itself while it runs and remembers them; the two first guesses here
        // are only where it starts from on a robot that has never run. "Turret learned" on
        // the Driver Station shows what it found.

        /** First guess: servo power per deg/s of turret speed, on top of friction. */
        public static double AIM_POWER_PER_DEG_PER_SEC =
                (1.0 - SERVO_DEADBAND_POWER) / Math.toDegrees(RAD_PER_SEC_AT_FULL_POWER);
        /**
         * Set true once AIM_POWER_PER_DEG_PER_SEC holds the "servo gain" read off the Driver
         * Station. Until the turret has measured it, it otherwise moves more gently.
         */
        public static boolean AIM_GAIN_MEASURED = false;
        /** First guess: the power of a short push that just moves the turret from rest. */
        public static double AIM_START_POWER = SERVO_DEADBAND_POWER;
        /** A push is never stronger than this. A push that climbs to it and still moves nothing stops the turret (fault). */
        public static double AIM_MAX_START_POWER = 0.30;
        /** Keep what the turret learned for the next OpMode and the next power-up. */
        public static boolean REMEMBER_LEARNED_VALUES = true;

        /**
         * How hard the turret is pulled toward the target. 0.37 is the most that does not
         * swing past; lower is gentler and slower.
         */
        public static double AIM_APPROACH_RATIO = 0.35;
        /** Time from setPower() until the servos react, seconds. Raise it if the turret swings past. */
        public static double AIM_SERVO_DELAY_SECONDS = 0.045;
        /** Time the turret takes to follow a change of power, seconds. Raise it if the turret swings past. */
        public static double AIM_LAG_SECONDS = 0.11;

        /** Inside this error the servos get no power at all. */
        public static double AIM_FINE_TOLERANCE_DEGREES = 0.25;
        /** Standing still on target, the turret is corrected again once the error passes this. */
        public static double AIM_HOLD_TOLERANCE_DEGREES = 0.5;
        /** If the turret cannot stop as finely as that, the band it stops in grows up to this. */
        public static double AIM_MAX_TOLERANCE_DEGREES = 1.5;

        /** The turret counts as aimed (isOnTarget) inside this error ... */
        public static double ANGLE_TOLERANCE_DEGREES = 1.0;
        /** ... and stays aimed until the error is larger than this. */
        public static double ANGLE_EXIT_TOLERANCE_DEGREES = 1.5;
        /** It only becomes aimed while it closes in no faster than this, deg/s. */
        public static double AIMED_MAX_SPEED_DEG_SEC = 25.0;

        public static boolean FREEZE_DURING_SHOT = true;
        /** A turret still on its way when the shot starts may finish aiming for this long before it is frozen. */
        public static double FREEZE_SETTLE_SECONDS = 0.8;
    }

    @Configurable
    public static final class ChassisAlign {
        public static boolean HOLD_TURRET_STRAIGHT = true;

        public static boolean FOLLOWER_HOLD_ENABLED = true;

        public static boolean OLD_ALIGN_ENABLED = false;

        public static double KP = 1.6;
        public static double KD = 0.12;
        public static double KS = 0.08;
        public static double MAX_TURN_POWER = 0.6;
        public static double TOLERANCE_DEGREES = 1.0;
        public static double EXIT_TOLERANCE_DEGREES = 2.0;
        public static double TRIM_DEGREES = 0.0;
    }

    /**
     * Limelight 3A camera (see {@code LimelightSubsystem}). It sits on the chassis to the right of
     * the turret, on a servo that tips it from looking forward, over the top, to looking backward.
     * It reads the AprilTags under the hive CELLS (manual TU13, sections 9.6 and 9.9).
     *
     * <p>Robot configuration: a Limelight 3A named {@link #NAME} and a servo named {@link #SERVO}.
     * Without them the robot runs as it did before: the camera jobs are skipped and the Driver
     * Station says so.
     *
     * <p>TODO(team): the values marked MEASURE are PLACEHOLDERS. Measure them on the robot and put
     * the real numbers here. Panels edits are lost when the Robot Controller app restarts.
     */
    @Configurable
    public static final class Limelight {
        public static final String NAME = "limelight";
        public static final String SERVO = "limelight_servo";

        // ---- What the camera is used for. Each one can be switched off on its own. ----
        /** False = the camera is ignored everywhere (Share then resets to the fixed Share pose again). */
        @Sorter(sort = 10) public static boolean ENABLED = true;
        /** The turret aim gets a small correction from the camera while a hive tag is in view. */
        @Sorter(sort = 20) public static boolean TURRET_TRIM_ENABLED = true;
        /** The RPM table is read with the camera's distance to the hive while a hive tag is in view. */
        @Sorter(sort = 30) public static boolean RPM_FROM_CAMERA_ENABLED = true;
        /** The autos show OK / WARNING / NO TAG for the start pose on their init screen. */
        @Sorter(sort = 40) public static boolean START_CHECK_ENABLED = true;

        /** Number of the AprilTag pipeline in the Limelight's own settings page. */
        @Sorter(sort = 50) public static int PIPELINE = 0;
        /** How often the Control Hub asks the camera for its newest result. */
        @Sorter(sort = 60) public static int POLL_RATE_HZ = 50;

        // ---- Servo ----
        /**
         * False = the servo is never commanded and the camera is taken to be in the FORWARD
         * position. Set true only after the two positions below are right for YOUR servo: a wrong
         * position drives the camera into the robot.
         */
        @Sorter(sort = 100) public static boolean SERVO_ENABLED = false;
        /** MEASURE: servo position that points the camera forward and up at the tags. */
        @Sorter(sort = 110) public static double FORWARD_SERVO_POSITION = 0.19;
        /** MEASURE: servo position that points the camera backward and up at the tags. */
        @Sorter(sort = 120) public static double BACKWARD_SERVO_POSITION = 0.81;
        /**
         * The camera turns to the back once the hive is this far past straight sideways, and to
         * the front again once it is this far before it. Stops it flipping back and forth.
         */
        @Sorter(sort = 130) public static double FACING_HYSTERESIS_DEG = 10.0;
        /** Camera frames are ignored for this long after the servo was told to move. */
        @Sorter(sort = 140) public static double SERVO_SETTLE_SECONDS = 0.6;

        // ---- Where the camera is on the robot ----
        // Pitch: 0 = level looking forward, 90 = straight up, 180 = level looking backward.
        // The tags are under the cells, about 50 in up, so the camera must look UP at them:
        // from the shooting spots they are 25 to 40 degrees above level.
        /** MEASURE: camera pitch in the FORWARD position. "Limelight pitch" on the Driver Station shows what the tags say. */
        @Sorter(sort = 200) public static double FORWARD_PITCH_DEG = 35.0;
        /** MEASURE: camera pitch in the BACKWARD position (145 = looking back, 35 above level). */
        @Sorter(sort = 210) public static double BACKWARD_PITCH_DEG = 145.0;
        /** MEASURE: lens left of the robot center, inches (the camera is on the right, so negative). */
        @Sorter(sort = 220) public static double CAMERA_Y_INCHES = -5.0;
        /** MEASURE: lens in front of the robot center in the FORWARD position, inches (behind = negative). */
        @Sorter(sort = 230) public static double FORWARD_X_INCHES = -4.0;
        /** MEASURE: lens above the tiles in the FORWARD position, inches. */
        @Sorter(sort = 240) public static double FORWARD_HEIGHT_INCHES = 12.0;
        /** MEASURE: lens in front of the robot center in the BACKWARD position, inches. */
        @Sorter(sort = 250) public static double BACKWARD_X_INCHES = -5.0;
        /** MEASURE: lens above the tiles in the BACKWARD position, inches. */
        @Sorter(sort = 260) public static double BACKWARD_HEIGHT_INCHES = 12.0;
        /** Camera turned left of straight ahead, degrees (0 = square to the robot). */
        @Sorter(sort = 270) public static double CAMERA_YAW_DEG = 0.0;
        /**
         * Camera tilted sideways, degrees. Leave 0 unless "Limelight tag heading" is off by the
         * same amount everywhere with the robot standing square: then change this until it agrees.
         */
        @Sorter(sort = 280) public static double CAMERA_ROLL_DEG = 0.0;
        /** A reading is thrown away when the tags say the pitch is more than this away from the value above. */
        @Sorter(sort = 290) public static double PITCH_TOLERANCE_DEG = 6.0;

        // ---- Where the tags are on the field (Pedro inches). Worked out from the manual's
        // drawings (TU13 figures 9-9, 9-10, 9-15, 9-17); check them on a real field. ----
        /** X of the middle of the red hive and of the blue hive (25.5 in apart around the field center). */
        @Sorter(sort = 300) public static double RED_HIVE_X_INCHES = 59.25;
        @Sorter(sort = 310) public static double BLUE_HIVE_X_INCHES = 84.75;
        /** Y of the pivot both hives tip around. */
        @Sorter(sort = 320) public static double HIVE_CENTER_Y_INCHES = 72.0;
        /** The four tags of a cluster are this far left and right of the hive's middle. */
        @Sorter(sort = 330) public static double TAG_OUTER_INCHES = 6.5;
        @Sorter(sort = 340) public static double TAG_INNER_INCHES = 2.75;
        /** Tags of a cell that is tipped UP (the one to shoot into): height, and distance from the pivot line. */
        @Sorter(sort = 350) public static double UP_CELL_TAG_HEIGHT_INCHES = 49.9;
        @Sorter(sort = 360) public static double UP_CELL_TAG_FROM_CENTER_INCHES = 13.0;
        /** The same for a cell that is tipped DOWN. */
        @Sorter(sort = 370) public static double DOWN_CELL_TAG_HEIGHT_INCHES = 35.6;
        @Sorter(sort = 380) public static double DOWN_CELL_TAG_FROM_CENTER_INCHES = 11.7;

        // ---- When a reading is trusted ----
        /** This many camera frames in a row must give a position before it is used. */
        @Sorter(sort = 400) public static int MIN_GOOD_FRAMES = 3;
        /** After the tags are lost the last reading is used for this long, then odometry alone. */
        @Sorter(sort = 410) public static double HOLD_SECONDS = 0.5;
        /** A camera frame older than this is thrown away. */
        @Sorter(sort = 420) public static double MAX_LATENCY_MS = 200.0;
        /** How much of each new frame goes into the reading (1 = no smoothing). */
        @Sorter(sort = 430) public static double FRAME_WEIGHT = 0.25;
        /**
         * Camera and odometry farther apart than this: the turret trim and the camera RPM are
         * NOT used (one of the two is badly wrong) and the Driver Station says so. Share still
         * relocalizes.
         */
        @Sorter(sort = 440) public static double MAX_AUTO_CORRECTION_INCHES = 12.0;
        /**
         * Tags of one strip at least this far apart: the distance to them is worked out from their
         * spacing (not from the Limelight's own distance), and the robot's heading can be worked
         * out from the tags.
         */
        @Sorter(sort = 450) public static double MIN_HEADING_BASELINE_INCHES = 6.0;

        // ---- Turret trim ----
        /** The camera never moves the turret aim by more than this. */
        @Sorter(sort = 500) public static double MAX_TURRET_TRIM_DEG = 4.0;
        /** The trim follows the camera (and fades out when the tags are lost) over about this long. */
        @Sorter(sort = 510) public static double TRIM_SMOOTH_SECONDS = 0.15;

        // ---- Start of auto check ----
        /** "OK" when X and Y are both within this of the configured start pose ... */
        @Sorter(sort = 600) public static double START_OK_INCHES = 2.0;
        /** ... and the heading is within this. */
        @Sorter(sort = 610) public static double START_OK_HEADING_DEG = 3.0;
    }

    @Configurable
    public static final class ShotSpots {
        public static boolean USE_WHEN_NEAR = true;

        public static double RELEASE_DISTANCE_INCHES = 5.0;

        public static double BOTTOM_ANGLE_SHOOT_RPM = ShooterSettings.BOTTOM_ANGLE_SHOOT_RPM;
        public static double BOTTOM_ANGLE_SHOOT_KP = ShooterSettings.BOTTOM_ANGLE_SHOOT_P;
        public static double BOTTOM_ANGLE_SHOOT_TURRET = ShooterSettings.BOTTOM_ANGLE_SHOOT_TURRET;

        public static double TOP_ANGLE_SHOOT_RPM = ShooterSettings.TOP_ANGLE_SHOOT_RPM;
        public static double TOP_ANGLE_SHOOT_KP = ShooterSettings.TOP_ANGLE_SHOOT_P;
        public static double TOP_ANGLE_SHOOT_TURRET = ShooterSettings.TOP_ANGLE_SHOOT_TURRET;

        public static double BOTTOM_SHOOT_RPM = ShooterSettings.BOTTOM_SHOOT_RPM;
        public static double BOTTOM_SHOOT_KP = ShooterSettings.BOTTOM_SHOOT_P;
        public static double BOTTOM_SHOOT_TURRET = ShooterSettings.BOTTOM_SHOOT_TURRET;

        public static double OPPOSE_POSE_RPM = ShooterSettings.OPPOSE_POSE_RPM;
        public static double OPPOSE_POSE_KP = ShooterSettings.OPPOSE_POSE_P;
        public static double OPPOSE_POSE_TURRET = ShooterSettings.OPPOSE_POSE_TURRET;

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

    @Configurable
    public static final class FlowerRamp {
        public static final String NAME = "flower";

        public static double FLOWER_UP = 0.95;

        public static double FLOWER_DOWN = .47;
    }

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

    public static final class Auto {
        public static final double SPIN_UP_TIMEOUT_MS = 3000.0;

        public static final double GATE_OPEN_WAIT_MS = 800.0;

        public static final double FEED_TIME_MS = 1000.0;
    }

    @Configurable
    public static final class ResetPoints {
        @Sorter(sort = 0) public static double SHARE_X = 7.4;
        @Sorter(sort = 1) public static double SHARE_Y = 134;
        @Sorter(sort = 2) public static double SHARE_HEADING_DEG = 0.0;

        @Sorter(sort = 10) public static double MENU_X = 11;
        @Sorter(sort = 11) public static double MENU_Y = 60;
        @Sorter(sort = 12) public static double MENU_HEADING_DEG = 0.0;

        public static Pose sharePose() {
            return new Pose(SHARE_X, SHARE_Y, Math.toRadians(SHARE_HEADING_DEG));
        }

        public static Pose menuPose() {
            return new Pose(MENU_X, MENU_Y, Math.toRadians(MENU_HEADING_DEG));
        }
    }

    public static final class Field {
        public static final Pose START_POSE = new Pose(59, 8, Math.toRadians(90.0));
        // The shooting spots come from ShooterSettings: change them there.
        public static final Pose OPPOSE_POSE = new Pose(ShooterSettings.OPPOSE_POSE_X,
                ShooterSettings.OPPOSE_POSE_Y, Math.toRadians(ShooterSettings.OPPOSE_POSE_HEADING));
        public static final Pose BOTTOM_SHOOT = new Pose(ShooterSettings.BOTTOM_SHOOT_X,
                ShooterSettings.BOTTOM_SHOOT_Y, Math.toRadians(ShooterSettings.BOTTOM_SHOOT_HEADING));
        public static final Pose BOTTOM_ANGLE_SHOOT = new Pose(ShooterSettings.BOTTOM_ANGLE_SHOOT_X,
                ShooterSettings.BOTTOM_ANGLE_SHOOT_Y, Math.toRadians(ShooterSettings.BOTTOM_ANGLE_SHOOT_HEADING));
        public static final Pose TOP_ANGLE_SHOOT = new Pose(ShooterSettings.TOP_ANGLE_SHOOT_X,
                ShooterSettings.TOP_ANGLE_SHOOT_Y, Math.toRadians(ShooterSettings.TOP_ANGLE_SHOOT_HEADING));
    }

    @Configurable
    public static final class MainAutoPoints {
        @Sorter(sort = 0) public static double START_X = 59;
        @Sorter(sort = 1) public static double START_Y = 8;
        @Sorter(sort = 2) public static double START_HEADING_DEG = 90;

        @Sorter(sort = 5) public static double FIRST_SHOT_RPM = 1900;
        @Sorter(sort = 6) public static double FIRST_SHOT_P = 0.02;
        @Sorter(sort = 5) public static double SECOND_SHOT_RPM = 1816;
        @Sorter(sort = 6) public static double SECOND_SHOT_P = 0.02;

        @Sorter(sort = 10) public static double POINT1_X = 11;
        @Sorter(sort = 11) public static double POINT1_Y = 25;
        @Sorter(sort = 12) public static double POINT1_HEADING_DEG = 270;

        @Sorter(sort = 20) public static double POINT2_X = 11;
        @Sorter(sort = 21) public static double POINT2_Y = 10;
        @Sorter(sort = 22) public static double POINT2_HEADING_DEG = 270;
        @Sorter(sort = 23) public static double POINT2_CONTROL1_X = 80;
        @Sorter(sort = 24) public static double POINT2_CONTROL1_Y = 15
                ;
        @Sorter(sort = 25) public static double POINT2_SPEED = 0.5;

        @Sorter(sort = 30) public static double POINT3_X = 59;
        @Sorter(sort = 31) public static double POINT3_Y = 127;
        @Sorter(sort = 32) public static double POINT3_HEADING_DEG = 270;
        @Sorter(sort = 33) public static double POINT3_CONTROL1_X = 30;
        @Sorter(sort = 34) public static double POINT3_CONTROL1_Y = 110;
        @Sorter(sort = 35) public static double POINT3_CONTROL2_X = 31;
        @Sorter(sort = 36) public static double POINT3_CONTROL2_Y = 100;

        @Sorter(sort = 40) public static double POINT4_X = 37;
        @Sorter(sort = 41) public static double POINT4_Y = 49;
        @Sorter(sort = 42) public static double POINT4_HEADING_DEG = 180;
        @Sorter(sort = 43) public static double POINT4_CONTROL1_X = 39;
        @Sorter(sort = 44) public static double POINT4_CONTROL1_Y = 100;
        @Sorter(sort = 45) public static double POINT4_CONTROL2_X = 24;
        @Sorter(sort = 46) public static double POINT4_CONTROL2_Y = 110;

        @Sorter(sort = 50) public static double POINT5_X = 16.5;
        @Sorter(sort = 51) public static double POINT5_Y = 49;
        @Sorter(sort = 52) public static double POINT5_HEADING_DEG = 180;

        @Sorter(sort = 60) public static double POINT6_X = 51;
        @Sorter(sort = 61) public static double POINT6_Y = 126.25;
        @Sorter(sort = 62) public static double POINT6_HEADING_DEG = 90;

        @Sorter(sort = 70) public static double PARK_X = 17;
        @Sorter(sort = 71) public static double PARK_Y = 90;
        @Sorter(sort = 72) public static double PARK_HEADING_DEG = 90;
    }

    /**
     * Path points for {@code ThreeTipAuto} (garden, top flower, left flower, park). Every pose
     * is X and Y in inches and HEADING_DEG in degrees (Pedro field frame); a control point has
     * X and Y only. A path starts where the one before it ended.
     */
    @Configurable
    public static final class ThreeTipAutoPoints {
        @Sorter(sort = 0) public static double START_X = 59;
        @Sorter(sort = 1) public static double START_Y = 8;
        @Sorter(sort = 2) public static double START_HEADING_DEG = 90;

        @Sorter(sort = 5) public static double FIRST_SHOT_RPM = 1900;
        @Sorter(sort = 6) public static double FIRST_SHOT_P = 0.02;
        @Sorter(sort = 7) public static double SECOND_SHOT_RPM = 1816;
        @Sorter(sort = 8) public static double SECOND_SHOT_P = 0.02;

        // Garden intake
        @Sorter(sort = 10) public static double POINT1_X = 10;
        @Sorter(sort = 11) public static double POINT1_Y = 10;
        @Sorter(sort = 12) public static double POINT1_HEADING_DEG = 270;
        @Sorter(sort = 13) public static double POINT1_CONTROL1_X = 10.9415;
        @Sorter(sort = 14) public static double POINT1_CONTROL1_Y = 32.7684;

        // Top flower approach / shot
        @Sorter(sort = 20) public static double POINT2_X = 52;
        @Sorter(sort = 21) public static double POINT2_Y = 114.5;
        @Sorter(sort = 22) public static double POINT2_HEADING_DEG = 90;
        @Sorter(sort = 23) public static double POINT2_CONTROL1_X = 29.1476;
        @Sorter(sort = 24) public static double POINT2_CONTROL1_Y = 120.4223;

        // Top flower intake
        @Sorter(sort = 30) public static double POINT3_X = 52;
        @Sorter(sort = 31) public static double POINT3_Y = 126;
        @Sorter(sort = 32) public static double POINT3_HEADING_DEG = 90;

        // Top angle shoot
        @Sorter(sort = 40) public static double POINT4_X = 32.1484;
        @Sorter(sort = 41) public static double POINT4_Y = 128.5189;
        @Sorter(sort = 42) public static double POINT4_HEADING_DEG = 90;
        @Sorter(sort = 43) public static double POINT4_CONTROL1_X = 30.8291;
        @Sorter(sort = 44) public static double POINT4_CONTROL1_Y = 86.0118;

        // Bottom shoot spot
        @Sorter(sort = 50) public static double POINT5_X = 56.7168;
        @Sorter(sort = 51) public static double POINT5_Y = 6.8355;
        @Sorter(sort = 52) public static double POINT5_HEADING_DEG = 90;
        @Sorter(sort = 53) public static double POINT5_CONTROL1_X = 17.7963;
        @Sorter(sort = 54) public static double POINT5_CONTROL1_Y = 39.7326;

        // Left flower intake
        @Sorter(sort = 60) public static double POINT6_X = 16.5;
        @Sorter(sort = 61) public static double POINT6_Y = 49;
        @Sorter(sort = 62) public static double POINT6_HEADING_DEG = 180;
        @Sorter(sort = 63) public static double POINT6_CONTROL1_X = 28.8911;
        @Sorter(sort = 64) public static double POINT6_CONTROL1_Y = 52.5563;

        // Bottom shoot spot, last shot
        @Sorter(sort = 70) public static double POINT7_X = 56.6196;
        @Sorter(sort = 71) public static double POINT7_Y = 6.5879;
        @Sorter(sort = 72) public static double POINT7_HEADING_DEG = 90;

        // Park
        @Sorter(sort = 80) public static double PARK_X = 9.1677;
        @Sorter(sort = 81) public static double PARK_Y = 92.2842;
        @Sorter(sort = 82) public static double PARK_HEADING_DEG = 90;
        @Sorter(sort = 83) public static double PARK_CONTROL1_X = 15.1952;
        @Sorter(sort = 84) public static double PARK_CONTROL1_Y = 55.6693;
    }

    @Configurable
    public static final class CircuitAutoPoints {
        @Sorter(sort = 0) public static double START_X = 59;
        @Sorter(sort = 1) public static double START_Y = 8;
        @Sorter(sort = 2) public static double START_HEADING_DEG = 90;

        @Sorter(sort = 5) public static double FIRST_SHOT_RPM = 1642;
        @Sorter(sort = 6) public static double FIRST_SHOT_P = 0.0245;

        @Sorter(sort = 5) public static double SECOND_SHOT_RPM = 1600;
        @Sorter(sort = 6) public static double SECOND_SHOT_P = 0.025;

        @Sorter(sort = 10) public static double POINT1_X = 11;
        @Sorter(sort = 11) public static double POINT1_Y = 25;
        @Sorter(sort = 12) public static double POINT1_HEADING_DEG = 270;

        @Sorter(sort = 20) public static double POINT2_X = 11;
        @Sorter(sort = 21) public static double POINT2_Y = 10;
        @Sorter(sort = 22) public static double POINT2_HEADING_DEG = 270;
        @Sorter(sort = 23) public static double POINT2_CONTROL1_X = 40;
        @Sorter(sort = 24) public static double POINT2_CONTROL1_Y = 15
                ;
        @Sorter(sort = 25) public static double POINT2_SPEED = 0.5;

        @Sorter(sort = 30) public static double POINT3_X = 60;
        @Sorter(sort = 31) public static double POINT3_Y = 126;
        @Sorter(sort = 32) public static double POINT3_HEADING_DEG = 270;
        @Sorter(sort = 33) public static double POINT3_CONTROL1_X = 30;
        @Sorter(sort = 34) public static double POINT3_CONTROL1_Y = 110;
        @Sorter(sort = 35) public static double POINT3_CONTROL2_X = 31;
        @Sorter(sort = 36) public static double POINT3_CONTROL2_Y = 100;

        @Sorter(sort = 40) public static double POINT4_X = 30;
        @Sorter(sort = 41) public static double POINT4_Y = 49;
        @Sorter(sort = 42) public static double POINT4_HEADING_DEG = 180;
        @Sorter(sort = 43) public static double POINT4_CONTROL1_X = 39;
        @Sorter(sort = 44) public static double POINT4_CONTROL1_Y = 100;
        @Sorter(sort = 45) public static double POINT4_CONTROL2_X = 24;
        @Sorter(sort = 46) public static double POINT4_CONTROL2_Y = 110;

        @Sorter(sort = 50) public static double POINT5_X = 17;
        @Sorter(sort = 51) public static double POINT5_Y = 49;
        @Sorter(sort = 52) public static double POINT5_HEADING_DEG = 180;

        @Sorter(sort = 60) public static double POINT6_X = 54.5;
        @Sorter(sort = 61) public static double POINT6_Y = 127;
        @Sorter(sort = 62) public static double POINT6_HEADING_DEG = 90;

        @Sorter(sort = 70) public static double PARK_X = 11;
        @Sorter(sort = 71) public static double PARK_Y = 90;
        @Sorter(sort = 72) public static double PARK_HEADING_DEG = 90;
    }

    @Configurable
    public static final class Auto2TipTurretConfig {
        @Sorter(sort = 0) public static double START_X = 59;
        @Sorter(sort = 1) public static double START_Y = 8;
        @Sorter(sort = 2) public static double START_HEADING_DEG = 90;

        @Sorter(sort = 5) public static double FIRST_SHOT_RPM = 1775;
        @Sorter(sort = 6) public static double FIRST_SHOT_P = 0.0318;

        @Sorter(sort = 7) public static double WAIT_BEFORE_FIRST_SHOT_MS = 500;

        @Sorter(sort = 10) public static double POINT1_X = 11;
        @Sorter(sort = 11) public static double POINT1_Y = 15;
        @Sorter(sort = 12) public static double POINT1_HEADING_DEG = 270;
        @Sorter(sort = 13) public static double POINT1_CONTROL1_X = 39.8272;
        @Sorter(sort = 14) public static double POINT1_CONTROL1_Y = 34.7449;

        @Sorter(sort = 20) public static double POINT2_X = 11;
        @Sorter(sort = 21) public static double POINT2_Y = 11;
        @Sorter(sort = 22) public static double POINT2_HEADING_DEG = 270;

        @Sorter(sort = 30) public static double POINT3_X = Field.TOP_ANGLE_SHOOT.x();
        @Sorter(sort = 31) public static double POINT3_Y = Field.TOP_ANGLE_SHOOT.y();
        @Sorter(sort = 32) public static double POINT3_HEADING_DEG =
                headingDegrees(Field.TOP_ANGLE_SHOOT);
        @Sorter(sort = 33) public static double POINT3_CONTROL1_X = 41.8772;
        @Sorter(sort = 34) public static double POINT3_CONTROL1_Y = 65;
        @Sorter(sort = 35) public static double POINT3_SHOT_RPM = 1775;
        @Sorter(sort = 36) public static double POINT3_SHOT_P = 0.032;

        @Sorter(sort = 40) public static double POINT4_X = 52;
        @Sorter(sort = 41) public static double POINT4_Y = 117;
        @Sorter(sort = 42) public static double POINT4_HEADING_DEG = 90;
        @Sorter(sort = 43) public static double POINT4_CONTROL1_X = 37.5;
        @Sorter(sort = 44) public static double POINT4_CONTROL1_Y = 84;

        @Sorter(sort = 50) public static double POINT5_X = 52;
        @Sorter(sort = 51) public static double POINT5_Y = 128;
        @Sorter(sort = 52) public static double POINT5_HEADING_DEG = 90;
        @Sorter(sort = 53) public static double POINT5_SHOT_RPM = 1650;
        @Sorter(sort = 54) public static double POINT5_SHOT_P = 0.0265;

        @Sorter(sort = 60) public static double POINT6_X = 52;
        @Sorter(sort = 61) public static double POINT6_Y = 117;
        @Sorter(sort = 62) public static double POINT6_HEADING_DEG = 90;

        @Sorter(sort = 70) public static double POINT7_X = 25;
        @Sorter(sort = 71) public static double POINT7_Y = 49;
        @Sorter(sort = 72) public static double POINT7_HEADING_DEG = 180;
        @Sorter(sort = 73) public static double POINT7_CONTROL1_X = 16;
        @Sorter(sort = 74) public static double POINT7_CONTROL1_Y = 96;

        @Sorter(sort = 80) public static double POINT8_X = 16.5;
        @Sorter(sort = 81) public static double POINT8_Y = 49;
        @Sorter(sort = 82) public static double POINT8_HEADING_DEG = 180;

        @Sorter(sort = 90) public static double POINT9_X = 25;
        @Sorter(sort = 91) public static double POINT9_Y = 49;
        @Sorter(sort = 92) public static double POINT9_HEADING_DEG = 180;

        @Sorter(sort = 100) public static double POINT10_X = 11;
        @Sorter(sort = 101) public static double POINT10_Y = 129;
        @Sorter(sort = 102) public static double POINT10_HEADING_DEG = 270;
        @Sorter(sort = 103) public static double POINT10_CONTROL1_X = 52;
        @Sorter(sort = 104) public static double POINT10_CONTROL1_Y = 106;
        @Sorter(sort = 105) public static double POINT10_SHOT_RPM = 1781;
        @Sorter(sort = 106) public static double POINT10_SHOT_P = 0.032;

        @Sorter(sort = 110) public static double WAIT_AFTER_INTAKE_START_MS = 750;
        @Sorter(sort = 111) public static double WAIT_AFTER_INTAKE_STOP_MS = 500;
        @Sorter(sort = 112) public static double WAIT_AT_WALL_MS = 1500;
        @Sorter(sort = 113) public static double POINT5_FEED_TIME_MS = 2000;

        private static double headingDegrees(Pose pose) {
            double degrees = Math.toDegrees(pose.heading()) % 360.0;
            if (degrees < 0.0) {
                degrees += 360.0;
            }
            return Math.round(degrees * 1000.0) / 1000.0;
        }
    }

    /**
     * Points, shot values and waits for the {@code 3TIP_HR} auto ({@code Auto_3TIP_HR}).
     * X and Y are inches, HEADING_DEG is degrees (Pedro field frame). Control points only have
     * X and Y.
     *
     * <p>Edit them in Panels (RobotConstants > ThreeTipHRConfig) before Play. Panels edits are
     * lost when the Robot Controller app restarts: copy the good values into this file.
     *
     * <p>Every shot spot has its own flywheel RPM, P and turret angle. They are used by this
     * auto only: changing one here changes nothing in TeleOp or in another auto.
     *
     * <p>TURRET_DEG is the turret angle on the robot in degrees, the number the Driver Station
     * shows as "TURRET ANGLE ... deg on robot": 0 points straight forward, a positive angle is
     * to the left (counterclockwise seen from above), a negative angle to the right. This auto
     * does not aim at the hive by itself. The turret turns to the angle of the next shot spot
     * as soon as the shot before it ends, at the moment the flywheels change to that spot's
     * RPM. Balls landing to the right of the cell, seen from the robot: make the angle larger.
     * Landing to the left: make it smaller. The turret takes the shortest way round from one
     * angle to the next.
     *
     * <p>TODO(team): no turret angle here was measured in this auto. Each one says below where
     * it comes from. To measure one, put the robot on the spot in Main TeleOp, set
     * TurretAngleTable.TUNING_MODE and change TUNING_ANGLE_DEG until the balls go in: that
     * number is the TURRET_DEG of the spot.
     */
    @Configurable
    public static final class ThreeTipHRConfig {
        @Sorter(sort = 0) public static double START_X = 31;
        @Sorter(sort = 1) public static double START_Y = 8;
        @Sorter(sort = 2) public static double START_HEADING_DEG = 90;

        // First shot: the robot drives from the start to point 0 and shoots there. It is within
        // an inch of points 8 and 10, so it starts with their RPM, P and turret angle.
        @Sorter(sort = 3) public static double POINT0_X = 30;
        @Sorter(sort = 4) public static double POINT0_Y = 16;
        @Sorter(sort = 5) public static double POINT0_HEADING_DEG = 60;
        @Sorter(sort = 6) public static double FIRST_SHOT_RPM = 1860;
        @Sorter(sort = 7) public static double FIRST_SHOT_P = 0.02;
        /** Nearly the same place as point 8: see {@link #POINT8_TURRET_DEG}. */
        @Sorter(sort = 8) public static double FIRST_SHOT_TURRET_DEG = 0;

        // Corner pick-up.
        @Sorter(sort = 10) public static double POINT1_X = 11;
        @Sorter(sort = 11) public static double POINT1_Y = 15;
        @Sorter(sort = 12) public static double POINT1_HEADING_DEG = 270;
        @Sorter(sort = 13) public static double POINT1_CONTROL1_X = 19.5193;
        @Sorter(sort = 14) public static double POINT1_CONTROL1_Y = 24.9186;
        /**
         * Which way round the robot turns on the way from point 0 (heading 60) to point 1
         * (heading 270). True is clockwise seen from above, 150 degrees, the way it has always
         * turned: the intake swings round on the side away from the left wall. False is
         * counterclockwise, 210 degrees: the intake swings round on the side of the left wall.
         */
        @Sorter(sort = 15) public static boolean POINT1_TURN_CLOCKWISE = true;
        /**
         * True follows path 1 and path 2 as one path: the robot goes through point 1 without
         * stopping and brakes once, for the corner (point 2). False is the old behavior: it
         * brakes to a stop at point 1, then drives the last 3 inches into the corner.
         */
        @Sorter(sort = 16) public static boolean JOIN_PATHS_1_AND_2 = true;

        @Sorter(sort = 20) public static double POINT2_X = 11;
        @Sorter(sort = 21) public static double POINT2_Y = 12;
        @Sorter(sort = 22) public static double POINT2_HEADING_DEG = 270;

        // Shot at the TOP_ANGLE_SHOOT place.
        @Sorter(sort = 30) public static double POINT3_X = 32;
        @Sorter(sort = 31) public static double POINT3_Y = 128;
        @Sorter(sort = 32) public static double POINT3_HEADING_DEG = 304;
        @Sorter(sort = 33) public static double POINT3_CONTROL1_X = 37.0694;
        @Sorter(sort = 34) public static double POINT3_CONTROL1_Y = 65.8735;
        /**
         * Not measured here. It is the RPM and P measured on 2026-12-28 at the BOTTOM_ANGLE_SHOOT
         * place, which is this place mirrored to the bottom half: the same distance from its
         * hive cell. Before that it was 1775 / 0.032, taken from Auto2TipTurret, which still
         * has the values from before that retune.
         */
        @Sorter(sort = 35) public static double POINT3_SHOT_RPM = 1800;
        @Sorter(sort = 36) public static double POINT3_SHOT_P = 0.02;
        /** Calculated from the hive position (59.25, 91). Not measured. */
        @Sorter(sort = 37) public static double POINT3_TURRET_DEG = 2;

        // Top flower: in at point 4, feed through the open gate at point 5.
        @Sorter(sort = 40) public static double POINT4_X = 52;
        @Sorter(sort = 41) public static double POINT4_Y = 117;
        @Sorter(sort = 42) public static double POINT4_HEADING_DEG = 90;
        @Sorter(sort = 43) public static double POINT4_CONTROL1_X = 51.5532;
        @Sorter(sort = 44) public static double POINT4_CONTROL1_Y = 105.3423;

        @Sorter(sort = 50) public static double POINT5_X = 52;
        @Sorter(sort = 51) public static double POINT5_Y = 127;
        @Sorter(sort = 52) public static double POINT5_HEADING_DEG = 90;
        /**
         * Not measured: an estimate. This spot is 30 in from the hive cell and every measured
         * spot is 42 in or more away, so it needs less speed than any of them. At 1650 (the
         * Auto2TipTurret value) the balls flew past the cell. Flying past it: lower. Falling
         * short of it: higher.
         */
        @Sorter(sort = 53) public static double POINT5_SHOT_RPM = 1816;
        @Sorter(sort = 54) public static double POINT5_SHOT_P = 0.02;
        /**
         * Calculated from the hive position (59.25, 91). Not measured. The robot faces the top
         * wall here, so the turret points backwards.
         */
        @Sorter(sort = 55) public static double POINT5_TURRET_DEG = -166;

        // Left flower: point 6 in front of it, point 7 into the wall.
        @Sorter(sort = 60) public static double POINT6_X = 25;
        @Sorter(sort = 61) public static double POINT6_Y = 49;
        @Sorter(sort = 62) public static double POINT6_HEADING_DEG = 180;
        @Sorter(sort = 63) public static double POINT6_CONTROL1_X = 48;
        @Sorter(sort = 64) public static double POINT6_CONTROL1_Y = 111;
        @Sorter(sort = 65) public static double POINT6_CONTROL2_X = 27;
        @Sorter(sort = 66) public static double POINT6_CONTROL2_Y = 93;

        @Sorter(sort = 70) public static double POINT7_X = 16.5;
        @Sorter(sort = 71) public static double POINT7_Y = 49;
        @Sorter(sort = 72) public static double POINT7_HEADING_DEG = 180;

        // Shot at the BOTTOM_ANGLE_SHOOT place.
        @Sorter(sort = 80) public static double POINT8_X = 30.5;
        @Sorter(sort = 81) public static double POINT8_Y = 16.8;
        @Sorter(sort = 82) public static double POINT8_HEADING_DEG = 60;
        @Sorter(sort = 83) public static double POINT8_CONTROL1_X = 32.1889;
        @Sorter(sort = 84) public static double POINT8_CONTROL1_Y = 52.7261;
        // The RPM and P measured at the BOTTOM_ANGLE_SHOOT place on 2026-12-28.
        @Sorter(sort = 85) public static double POINT8_SHOT_RPM = 1850;
        @Sorter(sort = 86) public static double POINT8_SHOT_P = 0.02;
        /**
         * Straight ahead, which is halfway between two values that disagree by 10 degrees:
         * ShooterSettings has 62 degrees on the field for this place, 5 to the left on the
         * robot, and the hive position (59.25, 53) gives 5 to the right. Measure this one.
         */
        @Sorter(sort = 87) public static double POINT8_TURRET_DEG = 0;

        // Pick-up along the left wall.
        @Sorter(sort = 90) public static double POINT9_X = 10;
        @Sorter(sort = 91) public static double POINT9_Y = 70;
        @Sorter(sort = 92) public static double POINT9_HEADING_DEG = 180;
        @Sorter(sort = 93) public static double POINT9_CONTROL1_X = 42;
        @Sorter(sort = 94) public static double POINT9_CONTROL1_Y = 78;

        // Back to the BOTTOM_ANGLE_SHOOT place for the last shot.
        @Sorter(sort = 100) public static double POINT10_X = 30.5;
        @Sorter(sort = 101) public static double POINT10_Y = 16.8;
        @Sorter(sort = 102) public static double POINT10_HEADING_DEG = 60;
        @Sorter(sort = 103) public static double POINT10_SHOT_RPM = 1850;
        @Sorter(sort = 104) public static double POINT10_SHOT_P = 0.02;
        /** The same place as point 8: see {@link #POINT8_TURRET_DEG}. */
        @Sorter(sort = 105) public static double POINT10_TURRET_DEG = 0;

        // Park.
        @Sorter(sort = 110) public static double POINT11_X = 17;
        @Sorter(sort = 111) public static double POINT11_Y = 90;
        @Sorter(sort = 112) public static double POINT11_HEADING_DEG = 90;

        @Sorter(sort = 120) public static double WAIT_AFTER_INTAKE_START_MS = 500;
        @Sorter(sort = 122) public static double WAIT_AT_WALL_MS = 1500;
        @Sorter(sort = 123) public static double POINT5_FEED_TIME_MS = 2500;
        /** Wait at point 9 (the pick-up along the left wall) before driving back to shoot. */
        @Sorter(sort = 124) public static double WAIT_AT_POINT9_MS = 750;
        /**
         * Delay before the flower ramp goes up while the robot drives away from a flower
         * (paths 6 and 8), so the ramp is clear of the flower first.
         */
        @Sorter(sort = 125) public static double FLOWER_UP_DELAY_MS = 500;
        /**
         * Path 6: time from telling the ramp to go up to telling it to go down again. The servo
         * needs time to move: raise it if the ramp does not get all the way up.
         */
        @Sorter(sort = 126) public static double PATH6_FLOWER_UP_TIME_MS = 100;
        /**
         * In each shot: how long the gate is open with the intake and transfer feeding the
         * balls. Raise it if a ball is still in the robot when the gate closes.
         */
        @Sorter(sort = 127) public static double SHOOT_FEED_TIME_MS = 600;

        /**
         * True drives the legs to and from the shooting places (paths 3, 8, 9, 10 and 11) with
         * the robot lined up with its direction of travel, nose first or tail first. A mecanum
         * drive is fastest that way (about 66 in/s) and slowest at an angle (about 45 in/s).
         * False goes back to turning evenly from the start heading to the end heading over the
         * whole path.
         */
        @Sorter(sort = 130) public static boolean FAST_HEADINGS = true;
        /**
         * Part of a fast leg (0 to 1) used at its start to turn to the direction of travel.
         * Smaller is faster: the robot is lined up sooner. It was 0.2.
         */
        @Sorter(sort = 131) public static double FAST_TURN_IN_FRACTION = 0.1;
        /**
         * Part of a fast leg (0 to 1) used at its end to turn to the end heading. Smaller is
         * faster, but the robot then arrives at a shot point with more of its turn still to do.
         * It was 0.25: go back towards that if a shot has to wait for "robot heading" (the
         * Driver Station line "Shot ...").
         */
        @Sorter(sort = 132) public static double FAST_TURN_OUT_FRACTION = 0.15;

        /**
         * A path is ended when the robot has not moved for this long while it follows it,
         * and the routine goes on with what comes next. Pedro only finishes a path when the
         * robot is past 97.5 % of it, so a robot that pushes against something before that
         * would follow that path until the autonomous is over. The Driver Station shows
         * "STUCK: path ended early at" when this has happened. 0 turns it off.
         */
        @Sorter(sort = 135) public static double PATH_STUCK_MS = 500;
        /**
         * True reads every encoder of a hub with one question per loop instead of one question
         * per encoder (the turret angle and both flywheel speeds), which makes each loop a few
         * milliseconds shorter. Read once, when INIT is pressed.
         */
        @Sorter(sort = 136) public static boolean BULK_READS = true;

        // ---- Before a shot the gate stays closed until the robot is ready, because balls
        // leave the moment the gate opens. The Driver Station line "Shot <spot>" shows how
        // long each shot waited and, if the wait ran out, what it was still waiting for. ----
        /**
         * The path to a shot point (0, 3, 8 and 10) also counts as finished once the robot has all
         * but stopped this close to the point. Otherwise it creeps over the last inch for half
         * a second before Pedro calls the path finished. 0 waits for Pedro.
         */
        @Sorter(sort = 140) public static double SHOT_ARRIVE_DISTANCE_IN = 2.5;
        /**
         * Ready to shoot: the robot heading is this close to the heading of the shot point.
         * This is a loose limit on purpose. Friction leaves the robot a degree or two off the
         * heading it holds, and waiting does not make that better; what makes the shot wait is
         * {@link #SHOT_MAX_TURN_DEG_PER_S}, which is only met once the robot has stopped
         * turning. The Driver Station line "Shot ..." shows the heading each shot left with.
         */
        @Sorter(sort = 141) public static double SHOT_HEADING_TOLERANCE_DEG = 5.0;
        /** Ready to shoot: the robot moves slower than this. */
        @Sorter(sort = 142) public static double SHOT_MAX_SPEED_IN_PER_S = 3.0;
        /** Ready to shoot: the robot turns slower than this. */
        @Sorter(sort = 143) public static double SHOT_MAX_TURN_DEG_PER_S = 10.0;
        /**
         * Ready to shoot: the three values above have all been met for this long without a
         * break, so the robot really stands still. The turret and the flywheels only have to
         * be right at the moment the gate opens.
         */
        @Sorter(sort = 144) public static double SHOT_SETTLE_MS = 100;
        /**
         * Shots at points 3, 8 and 10: the longest wait for "ready to shoot" before the balls
         * are fed anyway. The gate at point 5 waits no longer than this for the turret.
         */
        @Sorter(sort = 145) public static double SHOT_READY_TIMEOUT_MS = 800;
        /**
         * First shot (point 0): the same wait. It is longer because the flywheels start from a
         * stop at Play and the drive to point 0 is short.
         */
        @Sorter(sort = 146) public static double FIRST_SHOT_READY_TIMEOUT_MS = 1500;
    }

    /**
     * Points, shot values and waits for the {@code CB_3TIP_HR} auto ({@code Auto_CB_3TIP_HR}),
     * the combined 3 tip auto: the one that runs next to the alliance partner's auto.
     * X and Y are inches, HEADING_DEG is degrees (Pedro field frame). Control points only have
     * X and Y.
     *
     * <p>Order: shoot the preloads from the start position, collect at the left flower, shoot,
     * collect in the corner, shoot, park. All three shots are taken from the same place.
     * Nothing waits that does not have to: the only waits are the two for the balls, at the
     * flower wall and in the corner.
     *
     * <p>The points are the ones of the path drawn in the Pedro visualizer; "path 1" to
     * "path 7" below are its paths.
     *
     * <p>Edit them in Panels (RobotConstants > CBThreeTipHRConfig) before Play. Panels edits
     * are lost when the Robot Controller app restarts: copy the good values into this file.
     * They are used by this auto only: changing one here changes nothing in TeleOp or in
     * another auto.
     */
    @Configurable
    public static final class CBThreeTipHRConfig {
        // The start position. The preloads are shot from here, so it is the shoot place.
        @Sorter(sort = 0) public static double START_X = 59;
        @Sorter(sort = 1) public static double START_Y = 8;
        @Sorter(sort = 2) public static double START_HEADING_DEG = 90;

        /**
         * Wait at the start position, counted from Play, before the preloads are shot. 0: they
         * are shot as soon as the flywheels are at speed. The flywheels run through the wait.
         * It is for an alliance partner that needs the field first. From the start of the first
         * shot the rest takes about 14 s (14 to 16 s on 24 simulated robots that differ a
         * little; not measured on the real robot), the park being the last 2.5 s of that. So
         * with more than about 14 s here the park no longer fits into the 30 s (see
         * {@link #SKIP_PARK_IF_LATE}), and with more than about 16 s the third shot does not.
         */
        @Sorter(sort = 5) public static double WAIT_AT_START_MS = 0;

        // The shoot place for the second and the third shot: the start position again. The
        // robot faces the hive there, so the turret points straight forward.
        @Sorter(sort = 10) public static double SHOOT_X = 59;
        @Sorter(sort = 11) public static double SHOOT_Y = 8;
        @Sorter(sort = 12) public static double SHOOT_HEADING_DEG = 90;
        /**
         * The RPM and P of spot A of ShooterSettings (58, 12), as they were on 2027-01-02. They
         * are numbers of their own here: changing spot A does not change this auto.
         */
        @Sorter(sort = 13) public static double FIRST_SHOT_RPM = 1881;
        @Sorter(sort = 14) public static double FIRST_SHOT_P = 0.02;
        /** The second shot (the balls from the left flower): the same place, so the same values. */
        @Sorter(sort = 15) public static double SECOND_SHOT_RPM = 1881;
        @Sorter(sort = 16) public static double SECOND_SHOT_P = 0.02;
        /** The third shot (the balls from the corner): the same place, so the same values. */
        @Sorter(sort = 17) public static double THIRD_SHOT_RPM = 1881;
        @Sorter(sort = 18) public static double THIRD_SHOT_P = 0.02;

        /**
         * True holds the turret on {@link #TURRET_DEG} with its encoder for the whole auto, so
         * a hard turn of the robot cannot swing it away. False turns the turret off: its
         * servos get no power and it stays wherever it is.
         */
        @Sorter(sort = 20) public static boolean TURRET_ON = true;
        /**
         * The turret angle on the robot for the whole auto, degrees: 0 is straight forward, a
         * positive angle is to the left. Balls landing to the right of the cell, seen from the
         * robot: make it larger. Landing to the left: make it smaller.
         */
        @Sorter(sort = 21) public static double TURRET_DEG = 0;

        // Left flower: to the point in front of it (path 1), then into the wall (path 2), with
        // the ramp down and the intake and transfer running.
        @Sorter(sort = 30) public static double FLOWER_X = 25;
        @Sorter(sort = 31) public static double FLOWER_Y = 49;
        @Sorter(sort = 32) public static double FLOWER_HEADING_DEG = 180;
        @Sorter(sort = 33) public static double WALL_X = 16.5;
        @Sorter(sort = 34) public static double WALL_Y = 49;
        @Sorter(sort = 35) public static double WALL_HEADING_DEG = 180;
        /**
         * True follows path 1 and path 2 as one path: the robot goes through the point in front
         * of the flower without stopping and brakes once, for the wall. False brakes to a stop
         * in front of the flower, so that the robot is lined up with it before it drives in.
         */
        @Sorter(sort = 36) public static boolean JOIN_FLOWER_PATHS = false;
        /** Wait at the flower wall with the intake running. It is the 1500 ms of 3TIP_HR. */
        @Sorter(sort = 37) public static double WAIT_AT_WALL_MS = 1500;
        /**
         * Delay before the flower ramp goes up while the robot drives away from the flower, so
         * the ramp is clear of the flower first. It is the 500 ms of 3TIP_HR.
         */
        @Sorter(sort = 38) public static double FLOWER_UP_DELAY_MS = 500;

        // Back to the shoot place for the second shot (path 3), with the back of the robot
        // leading.
        @Sorter(sort = 40) public static double FLOWER_BACK_CONTROL1_X = 46.0096;
        @Sorter(sort = 41) public static double FLOWER_BACK_CONTROL1_Y = 32.1142;

        // Corner pick-up, with the intake leading: to the point above the corner (path 4),
        // then the last 3 inches into it (path 5).
        @Sorter(sort = 50) public static double CORNER_APPROACH_X = 11;
        @Sorter(sort = 51) public static double CORNER_APPROACH_Y = 15;
        @Sorter(sort = 52) public static double CORNER_APPROACH_HEADING_DEG = 270;
        @Sorter(sort = 53) public static double CORNER_CONTROL1_X = 34.3632;
        @Sorter(sort = 54) public static double CORNER_CONTROL1_Y = 33.4832;
        @Sorter(sort = 55) public static double CORNER_X = 11;
        @Sorter(sort = 56) public static double CORNER_Y = 12;
        @Sorter(sort = 57) public static double CORNER_HEADING_DEG = 270;
        /**
         * True follows path 4 and path 5 as one path: the robot goes through the point above
         * the corner without stopping and brakes once, for the corner. 3TIP_HR drives into the
         * same corner this way. False brakes to a stop above the corner first.
         */
        @Sorter(sort = 58) public static boolean JOIN_CORNER_PATHS = true;
        /**
         * Wait in the corner with the intake running, before driving back. The intake keeps
         * running on the way back, so this only has to be long enough for the last ball to be
         * caught. It is the 500 ms that 3TIP_HR waits in the same corner.
         */
        @Sorter(sort = 59) public static double WAIT_AT_CORNER_MS = 500;

        // Back to the shoot place for the third shot (path 6), with the back of the robot
        // leading.
        @Sorter(sort = 60) public static double CORNER_BACK_CONTROL1_X = 33.9803;
        @Sorter(sort = 61) public static double CORNER_BACK_CONTROL1_Y = 34.9302;

        // Park (path 7).
        @Sorter(sort = 70) public static double PARK_X = 17;
        @Sorter(sort = 71) public static double PARK_Y = 90;
        @Sorter(sort = 72) public static double PARK_HEADING_DEG = 90;
        @Sorter(sort = 73) public static double PARK_CONTROL1_X = 14.8318;
        @Sorter(sort = 74) public static double PARK_CONTROL1_Y = 45.9457;
        /**
         * True skips the park when it is too late for it: after the third shot the robot only
         * starts the drive to the park place if at least {@link #PARK_NEEDS_MS} are left of
         * the 30 s of the autonomous. With less it stays at the shoot place, instead of being
         * stopped somewhere on the way. That only happens with a long {@link #WAIT_AT_START_MS}.
         * False always drives to the park place, however late it is (for practice without the
         * 30 s timer).
         */
        @Sorter(sort = 75) public static boolean SKIP_PARK_IF_LATE = true;
        /**
         * How long the drive from the shoot place to the park place takes. About 2.2 s in the
         * simulator (2.2 to 2.6 s on robots that differ a little), not measured on the robot:
         * in the robot log it is the time from the line "Step 'to park'" to "Step 'parked'".
         * A value that is too small sends the robot off with too little time (it is then
         * stopped on the way); one that is too large skips a park that would have fitted.
         */
        @Sorter(sort = 76) public static double PARK_NEEDS_MS = 2500;

        /**
         * In each shot: how long the gate is open with the intake and transfer feeding the
         * balls. Raise it if a ball is still in the robot when the gate closes.
         */
        @Sorter(sort = 80) public static double SHOOT_FEED_TIME_MS = 600;

        /**
         * True drives the five long legs (to the flower, back, to the corner, back and to the
         * park place) with the robot lined up with its direction of travel, nose first or tail
         * first. A mecanum drive is fastest that way (about 66 in/s) and slowest at an angle
         * (about 45 in/s). False turns evenly from the start heading to the end heading over
         * the whole path.
         */
        @Sorter(sort = 90) public static boolean FAST_HEADINGS = true;
        /** Part of a fast leg (0 to 1) used at its start to turn to the direction of travel. */
        @Sorter(sort = 91) public static double FAST_TURN_IN_FRACTION = 0.1;
        /** Part of a fast leg (0 to 1) used at its end to turn to the end heading. */
        @Sorter(sort = 92) public static double FAST_TURN_OUT_FRACTION = 0.15;

        /**
         * A path is ended when the robot has not moved for this long while it follows it,
         * and the routine goes on with what comes next. Pedro only finishes a path when the
         * robot is past 97.5 % of it, so a robot that pushes against something before that
         * (the flower, the balls or the walls of the corner) would follow that path until the
         * autonomous is over. The Driver Station shows "STUCK: path ended early at" when this
         * has happened. 0 turns it off.
         */
        @Sorter(sort = 100) public static double PATH_STUCK_MS = 500;
        /**
         * True reads every encoder of a hub with one question per loop instead of one question
         * per encoder (the turret angle and both flywheel speeds), which makes each loop a few
         * milliseconds shorter. Read once, when INIT is pressed.
         */
        @Sorter(sort = 101) public static boolean BULK_READS = true;

        // ---- Before a shot the gate stays closed until the robot is ready, because balls
        // leave the moment the gate opens. The Driver Station line "Shot <spot>" shows how
        // long each shot waited and, if the wait ran out, what it was still waiting for. ----
        /**
         * The path to the shoot place, to the flower wall or into the corner also counts as
         * finished once the robot has all but stopped this close to its end. Otherwise it
         * creeps over the last inch for half a second before Pedro calls the path finished.
         * 0 waits for Pedro.
         */
        @Sorter(sort = 110) public static double SHOT_ARRIVE_DISTANCE_IN = 2.5;
        /**
         * Ready to shoot: the robot heading is this close to the heading of the shoot place.
         * A loose limit on purpose: friction leaves the robot a degree or two off the heading
         * it holds, and waiting does not make that better.
         */
        @Sorter(sort = 111) public static double SHOT_HEADING_TOLERANCE_DEG = 5.0;
        /** Ready to shoot: the robot moves slower than this. */
        @Sorter(sort = 112) public static double SHOT_MAX_SPEED_IN_PER_S = 3.0;
        /** Ready to shoot: the robot turns slower than this. */
        @Sorter(sort = 113) public static double SHOT_MAX_TURN_DEG_PER_S = 10.0;
        /**
         * Ready to shoot: the three values above have all been met for this long without a
         * break, so the robot really stands still. The turret and the flywheels only have to
         * be right at the moment the gate opens.
         */
        @Sorter(sort = 114) public static double SHOT_SETTLE_MS = 100;
        /**
         * Second and third shot: the longest wait for "ready to shoot" before the balls are
         * fed anyway.
         */
        @Sorter(sort = 115) public static double SHOT_READY_TIMEOUT_MS = 800;
        /**
         * First shot: the same wait, counted from Play (with a {@link #WAIT_AT_START_MS}, from
         * the end of that wait). It is longer because the flywheels start from a stop at Play:
         * in the simulator they are at speed after 0.6 to 1.3 s, which is not measured on the
         * robot. It only sets how long a flywheel that is late is waited for. The gate opens
         * the moment both are at speed, however large this value is.
         */
        @Sorter(sort = 116) public static double FIRST_SHOT_READY_TIMEOUT_MS = 1500;
    }
}
