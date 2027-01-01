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
    }

    @Configurable
    public static final class Intake {
        public static final String MOTOR = "intake";
        public static final String TRANSFER_MOTOR = "transfer";

        public static double TRANSFER_TICKS_PER_REV = 28.0;

        public static double TRANSFER_TARGET_RPM = 1420;

        public static double TRANSFER_KP = 55.0;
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
        public static double SHOOTER_CALCULATOR_KP = 0;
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

        /** True lets a finger on the Gamepad 1 touchpad move the turret left / right (Main TeleOp). */
        public static boolean TOUCHPAD_JOG_ENABLED = true;
        /**
         * How far from the middle of the touchpad the finger must be before the turret moves.
         * The touchpad reads -1 at its left edge, 0 in the middle and +1 at its right edge.
         */
        public static double TOUCHPAD_JOG_DEADZONE = 0.25;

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
        @Sorter(sort = 20) public static double PRELOAD_P = 0;
        @Sorter(sort = 30) public static double PRELOAD_TURRET_DEG = 0;

        // ---- TOP_ANGLE_SHOOT_1 ----
        @Sorter(sort = 40) public static double TOP_SHOOT_1_RPM = 1775;
        @Sorter(sort = 50) public static double TOP_SHOOT_1_P = 0;
        @Sorter(sort = 60) public static double TOP_SHOOT_1_TURRET_DEG = 0;

        // ---- TOP_ANGLE_SHOOT_2 ----
        @Sorter(sort = 70) public static double TOP_SHOOT_2_RPM = 1775;
        @Sorter(sort = 80) public static double TOP_SHOOT_2_P = 0;
        @Sorter(sort = 90) public static double TOP_SHOOT_2_TURRET_DEG = 0;

        // ---- BOTTOM_ANGLE_SHOOT_1 ----
        @Sorter(sort = 100) public static double BOTTOM_SHOOT_1_RPM = 1775;
        @Sorter(sort = 110) public static double BOTTOM_SHOOT_1_P = 0;
        @Sorter(sort = 120) public static double BOTTOM_SHOOT_1_TURRET_DEG = 0;

        // ---- BOTTOM_ANGLE_SHOOT_2 ----
        @Sorter(sort = 130) public static double BOTTOM_SHOOT_2_RPM = 1775;
        @Sorter(sort = 140) public static double BOTTOM_SHOOT_2_P = 0;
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
     * TeleOp shoot (Gamepad 2 R1) mode, switchable in Panels (RobotConstants > TeleOpShoot).
     * Old: opens the gate and feeds until R1 is released. New: two short passes (gate wait
     * and feed each), then stops.
     */
    @Configurable
    public static final class TeleOpShoot {
        /** true = new two-pass shot, false = old (feed while R1 is held). */
        public static boolean TWO_PASS = true;
        public static double PASS_GATE_WAIT_MS = 100.0;
        public static double PASS_FEED_MS = 100.0;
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

        @Sorter(sort = 5) public static double FIRST_SHOT_RPM = 1642;
        @Sorter(sort = 6) public static double FIRST_SHOT_P = 0;
        @Sorter(sort = 5) public static double SECOND_SHOT_RPM = 1600;
        @Sorter(sort = 6) public static double SECOND_SHOT_P = 0;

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

        @Sorter(sort = 60) public static double POINT6_X = 52;
        @Sorter(sort = 61) public static double POINT6_Y = 126;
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
        @Sorter(sort = 0) public static double START_X = 56.7967;
        @Sorter(sort = 1) public static double START_Y = 6.5659;
        @Sorter(sort = 2) public static double START_HEADING_DEG = 90;

        @Sorter(sort = 5) public static double FIRST_SHOT_RPM = 1642;
        @Sorter(sort = 6) public static double FIRST_SHOT_P = 0;
        @Sorter(sort = 7) public static double SECOND_SHOT_RPM = 1600;
        @Sorter(sort = 8) public static double SECOND_SHOT_P = 0;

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
        @Sorter(sort = 6) public static double FIRST_SHOT_P = 0;

        @Sorter(sort = 5) public static double SECOND_SHOT_RPM = 1600;
        @Sorter(sort = 6) public static double SECOND_SHOT_P = 0;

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
        @Sorter(sort = 6) public static double FIRST_SHOT_P = 0;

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
        @Sorter(sort = 36) public static double POINT3_SHOT_P = 0;

        @Sorter(sort = 40) public static double POINT4_X = 52;
        @Sorter(sort = 41) public static double POINT4_Y = 117;
        @Sorter(sort = 42) public static double POINT4_HEADING_DEG = 90;
        @Sorter(sort = 43) public static double POINT4_CONTROL1_X = 37.5;
        @Sorter(sort = 44) public static double POINT4_CONTROL1_Y = 84;

        @Sorter(sort = 50) public static double POINT5_X = 52;
        @Sorter(sort = 51) public static double POINT5_Y = 128;
        @Sorter(sort = 52) public static double POINT5_HEADING_DEG = 90;
        @Sorter(sort = 53) public static double POINT5_SHOT_RPM = 1650;
        @Sorter(sort = 54) public static double POINT5_SHOT_P = 0;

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
        @Sorter(sort = 106) public static double POINT10_SHOT_P = 0;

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

        // The RPM and P that spot B of ShooterSettings (34, 14) has since the 2026-12-28 retune.
        @Sorter(sort = 5) public static double FIRST_SHOT_RPM = 1684;
        @Sorter(sort = 6) public static double FIRST_SHOT_P = 0;
        /**
         * Spot B scores with the turret at 59 degrees on the field, 31 to the right on the
         * robot. The start position is 7 in from spot B, which makes it 30.5.
         */
        @Sorter(sort = 7) public static double FIRST_SHOT_TURRET_DEG = -29;

        // Corner pick-up.
        @Sorter(sort = 10) public static double POINT1_X = 11;
        @Sorter(sort = 11) public static double POINT1_Y = 15;
        @Sorter(sort = 12) public static double POINT1_HEADING_DEG = 270;
        @Sorter(sort = 13) public static double POINT1_CONTROL1_X = 19.5193;
        @Sorter(sort = 14) public static double POINT1_CONTROL1_Y = 24.9186;
        /**
         * Which way round the robot turns on the way to point 1. From heading 90 to heading 270
         * is half a turn, so neither way is shorter and it has to be said here. True is
         * clockwise seen from above, the way it has always turned: the intake swings round on
         * the side away from the left wall. False is counterclockwise: the intake swings round
         * on the side of the left wall.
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
        @Sorter(sort = 35) public static double POINT3_SHOT_RPM = 1685;
        @Sorter(sort = 36) public static double POINT3_SHOT_P = 0;
        /** Calculated from the hive position (59.25, 91). Not measured. */
        @Sorter(sort = 37) public static double POINT3_TURRET_DEG = 2;

        // Top flower: in at point 4, feed through the open gate at point 5.
        @Sorter(sort = 40) public static double POINT4_X = 52;
        @Sorter(sort = 41) public static double POINT4_Y = 117;
        @Sorter(sort = 42) public static double POINT4_HEADING_DEG = 90;
        @Sorter(sort = 43) public static double POINT4_CONTROL1_X = 51.5532;
        @Sorter(sort = 44) public static double POINT4_CONTROL1_Y = 105.3423;

        @Sorter(sort = 50) public static double POINT5_X = 52;
        @Sorter(sort = 51) public static double POINT5_Y = 125;
        @Sorter(sort = 52) public static double POINT5_HEADING_DEG = 90;
        /**
         * Not measured: an estimate. This spot is 30 in from the hive cell and every measured
         * spot is 42 in or more away, so it needs less speed than any of them. At 1650 (the
         * Auto2TipTurret value) the balls flew past the cell. Flying past it: lower. Falling
         * short of it: higher.
         */
        @Sorter(sort = 53) public static double POINT5_SHOT_RPM = 1550;
        @Sorter(sort = 54) public static double POINT5_SHOT_P = 0;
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
        @Sorter(sort = 80) public static double POINT8_X = 30;
        @Sorter(sort = 81) public static double POINT8_Y = 16;
        @Sorter(sort = 82) public static double POINT8_HEADING_DEG = 57;
        @Sorter(sort = 83) public static double POINT8_CONTROL1_X = 32.1889;
        @Sorter(sort = 84) public static double POINT8_CONTROL1_Y = 52.7261;
        // The RPM and P measured at the BOTTOM_ANGLE_SHOOT place on 2026-12-28.
        @Sorter(sort = 85) public static double POINT8_SHOT_RPM = 1685;
        @Sorter(sort = 86) public static double POINT8_SHOT_P = 0;
        /**
         * Straight ahead, which is halfway between two values that disagree by 10 degrees:
         * ShooterSettings has 62 degrees on the field for this place, 5 to the left on the
         * robot, and the hive position (59.25, 53) gives 5 to the right. Measure this one.
         */
        @Sorter(sort = 87) public static double POINT8_TURRET_DEG = 0;

        // Pick-up along the left wall.
        @Sorter(sort = 90) public static double POINT9_X = 9;
        @Sorter(sort = 91) public static double POINT9_Y = 70;
        @Sorter(sort = 92) public static double POINT9_HEADING_DEG = 180;
        @Sorter(sort = 93) public static double POINT9_CONTROL1_X = 42;
        @Sorter(sort = 94) public static double POINT9_CONTROL1_Y = 78;

        // Back to the BOTTOM_ANGLE_SHOOT place for the last shot.
        @Sorter(sort = 100) public static double POINT10_X = 30;
        @Sorter(sort = 101) public static double POINT10_Y = 16;
        @Sorter(sort = 102) public static double POINT10_HEADING_DEG = 57;
        @Sorter(sort = 103) public static double POINT10_SHOT_RPM = 1685;
        @Sorter(sort = 104) public static double POINT10_SHOT_P = 0;
        /** The same place as point 8: see {@link #POINT8_TURRET_DEG}. */
        @Sorter(sort = 105) public static double POINT10_TURRET_DEG = 0;

        // Park.
        @Sorter(sort = 110) public static double POINT11_X = 12;
        @Sorter(sort = 111) public static double POINT11_Y = 91;
        @Sorter(sort = 112) public static double POINT11_HEADING_DEG = 90;

        @Sorter(sort = 120) public static double WAIT_AFTER_INTAKE_START_MS = 500;
        @Sorter(sort = 122) public static double WAIT_AT_WALL_MS = 1500;
        @Sorter(sort = 123) public static double POINT5_FEED_TIME_MS = 2000;
        /** Wait at point 9 (the pick-up along the left wall) before driving back to shoot. */
        @Sorter(sort = 124) public static double WAIT_AT_POINT9_MS = 750;
        /**
         * Delay before the flower ramp goes up while the robot drives away from a flower
         * (paths 6 and 8), so the ramp is clear of the flower first.
         */
        @Sorter(sort = 125) public static double FLOWER_UP_DELAY_MS = 500;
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
         * milliseconds shorter. Read once, when INIT is pressed. The Driver Station line
         * "Loop time" shows the difference.
         */
        @Sorter(sort = 136) public static boolean BULK_READS = true;

        // ---- Before a shot the gate stays closed until the robot is ready, because balls
        // leave the moment the gate opens. The Driver Station line "Shot <spot>" shows how
        // long each shot waited and, if the wait ran out, what it was still waiting for. ----
        /**
         * The path to a shot point (3, 8 and 10) also counts as finished once the robot has all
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
         * First shot: the same wait. It is longer because the flywheels start from a stop at
         * Play and the turret has to turn to {@link #FIRST_SHOT_TURRET_DEG}.
         */
        @Sorter(sort = 146) public static double FIRST_SHOT_READY_TIMEOUT_MS = 2000;
    }

    /**
     * Points, shot values and waits for the {@code CB_3TIP_HR} auto ({@code Auto_CB_3TIP_HR}),
     * the combined 3 tip auto: the one that runs next to the alliance partner's auto.
     * X and Y are inches, HEADING_DEG is degrees (Pedro field frame). Control points only have
     * X and Y.
     *
     * <p>Order: wait at the start, strafe to the shoot place, wait there, shoot the preloads,
     * collect the balls in the corner, shoot those from the same place, and park if there is
     * still time for it.
     *
     * <p>Edit them in Panels (RobotConstants > CBThreeTipHRConfig) before Play. Panels edits
     * are lost when the Robot Controller app restarts: copy the good values into this file.
     * They are used by this auto only: changing one here changes nothing in TeleOp or in
     * another auto.
     */
    @Configurable
    public static final class CBThreeTipHRConfig {
        @Sorter(sort = 0) public static double START_X = 11;
        @Sorter(sort = 1) public static double START_Y = 15;
        @Sorter(sort = 2) public static double START_HEADING_DEG = 90;

        // ---- The two waits. Everything after them is driven as fast as the robot can. ----
        // What that fast part takes, counted from the start of the first shot (simulated on
        // 24 robots that differ a little, not measured on the real robot): in the corner
        // after 2.5 to 3.0 s, second shot finished after 5.6 to 6.5 s, parked after 7.6 to
        // 8.9 s. The autonomous is 30 s long. With 6000 + 21000 the first shot starts at 27 s,
        // so the autonomous ends with the robot in the corner; for the second shot the two
        // waits together have to be about 23.5 s or less, for the park as well about 21 s.
        /** Wait at the start position, counted from Play, before the robot goes to the shoot place. */
        @Sorter(sort = 5) public static double WAIT_AT_START_MS = 6000;
        /**
         * Wait before the preloads are shot, counted from the end of the wait above. The drive
         * to the shoot place (a bit over 1 s) is part of it, so the first shot starts
         * WAIT_AT_START_MS + WAIT_AT_SHOOT_MS after Play, however long that drive took: with
         * 6000 and 21000, at 27 s.
         */
        @Sorter(sort = 6) public static double WAIT_AT_SHOOT_MS = 21000;

        // The shoot place: both shots are taken from here. It is spot A of ShooterSettings,
        // where the robot faces the hive, so the turret points straight forward.
        @Sorter(sort = 10) public static double SHOOT_X = 58;
        @Sorter(sort = 11) public static double SHOOT_Y = 14;
        @Sorter(sort = 12) public static double SHOOT_HEADING_DEG = 90;
        /**
         * Not measured in this auto. The RPM is the one of spot A of ShooterSettings (58, 15),
         * measured on 2026-12-28; the P is the one every shot of 3TIP_HR uses.
         */
        @Sorter(sort = 13) public static double FIRST_SHOT_RPM = 1665;
        @Sorter(sort = 14) public static double FIRST_SHOT_P = 0;
        /** The second shot (the balls from the corner): the same place, so the same values. */
        @Sorter(sort = 15) public static double SECOND_SHOT_RPM = 1665;
        @Sorter(sort = 16) public static double SECOND_SHOT_P = 0;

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

        // Corner pick-up, with the intake leading.
        @Sorter(sort = 30) public static double CORNER_X = 11;
        @Sorter(sort = 31) public static double CORNER_Y = 12;
        @Sorter(sort = 32) public static double CORNER_HEADING_DEG = 270;
        @Sorter(sort = 33) public static double CORNER_CONTROL1_X = 10;
        @Sorter(sort = 34) public static double CORNER_CONTROL1_Y = 32;
        /**
         * Wait in the corner with the intake running, before driving back. The intake keeps
         * running on the way back, so this only has to be long enough for the last ball to be
         * caught. It is the 500 ms that 3TIP_HR waits in the same corner.
         */
        @Sorter(sort = 35) public static double WAIT_AT_CORNER_MS = 500;

        // Back to the shoot place for the second shot, with the back of the robot leading.
        @Sorter(sort = 40) public static double BACK_CONTROL1_X = 34;
        @Sorter(sort = 41) public static double BACK_CONTROL1_Y = 20;

        // Park.
        @Sorter(sort = 50) public static double PARK_X = 11;
        @Sorter(sort = 51) public static double PARK_Y = 90;
        @Sorter(sort = 52) public static double PARK_HEADING_DEG = 90;
        @Sorter(sort = 53) public static double PARK_CONTROL1_X = 28.2588;
        @Sorter(sort = 54) public static double PARK_CONTROL1_Y = 39.1337;
        /**
         * True skips the park when it is too late for it: after the second shot the robot only
         * starts the drive to the park place if at least {@link #PARK_NEEDS_MS} are left of
         * the 30 s of the autonomous. With less it stays at the shoot place, instead of being
         * stopped somewhere on the way. False always drives to the park place, however late it
         * is (for practice without the 30 s timer).
         */
        @Sorter(sort = 55) public static boolean SKIP_PARK_IF_LATE = true;
        /**
         * How long the drive from the shoot place to the park place takes. About 2.1 s in the
         * simulator (2.0 to 2.4 s on robots that differ a little), not measured on the robot:
         * on the Driver Station it is the time from "to park" to "parked" on the line "Step
         * times". A value that is too small sends the robot off with too little time (it is
         * then stopped on the way); one that is too large skips a park that would have fitted.
         */
        @Sorter(sort = 56) public static double PARK_NEEDS_MS = 2100;

        /**
         * In each shot: how long the gate is open with the intake and transfer feeding the
         * balls. Raise it if a ball is still in the robot when the gate closes.
         */
        @Sorter(sort = 60) public static double SHOOT_FEED_TIME_MS = 600;

        /**
         * True drives the three fast legs (to the corner, back and to the park place) with the
         * robot lined up with its direction of travel, nose first or tail first. A mecanum
         * drive is fastest that way (about 66 in/s) and slowest at an angle (about 45 in/s).
         * False turns evenly from the start heading to the end heading over the whole path.
         */
        @Sorter(sort = 70) public static boolean FAST_HEADINGS = true;
        /** Part of a fast leg (0 to 1) used at its start to turn to the direction of travel. */
        @Sorter(sort = 71) public static double FAST_TURN_IN_FRACTION = 0.1;
        /** Part of a fast leg (0 to 1) used at its end to turn to the end heading. */
        @Sorter(sort = 72) public static double FAST_TURN_OUT_FRACTION = 0.15;

        /**
         * A path is ended when the robot has not moved for this long while it follows it,
         * and the routine goes on with what comes next. Pedro only finishes a path when the
         * robot is past 97.5 % of it, so a robot that pushes against something before that
         * (the balls or the walls of the corner) would follow that path until the autonomous
         * is over. The Driver Station shows "STUCK: path ended early at" when this has
         * happened. 0 turns it off.
         */
        @Sorter(sort = 80) public static double PATH_STUCK_MS = 500;
        /**
         * True reads every encoder of a hub with one question per loop instead of one question
         * per encoder (the turret angle and both flywheel speeds), which makes each loop a few
         * milliseconds shorter. Read once, when INIT is pressed.
         */
        @Sorter(sort = 81) public static boolean BULK_READS = true;

        // ---- Before a shot the gate stays closed until the robot is ready, because balls
        // leave the moment the gate opens. The Driver Station line "Shot <spot>" shows how
        // long each shot waited and, if the wait ran out, what it was still waiting for. ----
        /**
         * The path to the shoot place also counts as finished once the robot has all but
         * stopped this close to it. Otherwise it creeps over the last inch for half a second
         * before Pedro calls the path finished. 0 waits for Pedro.
         */
        @Sorter(sort = 90) public static double SHOT_ARRIVE_DISTANCE_IN = 2.5;
        /**
         * Ready to shoot: the robot heading is this close to the heading of the shoot place.
         * A loose limit on purpose: friction leaves the robot a degree or two off the heading
         * it holds, and waiting does not make that better.
         */
        @Sorter(sort = 91) public static double SHOT_HEADING_TOLERANCE_DEG = 5.0;
        /** Ready to shoot: the robot moves slower than this. */
        @Sorter(sort = 92) public static double SHOT_MAX_SPEED_IN_PER_S = 3.0;
        /** Ready to shoot: the robot turns slower than this. */
        @Sorter(sort = 93) public static double SHOT_MAX_TURN_DEG_PER_S = 10.0;
        /**
         * Ready to shoot: the three values above have all been met for this long without a
         * break, so the robot really stands still. The turret and the flywheels only have to
         * be right at the moment the gate opens.
         */
        @Sorter(sort = 94) public static double SHOT_SETTLE_MS = 100;
        /**
         * The longest a shot waits for "ready to shoot" before the balls are fed anyway. For
         * the first shot it counts from the end of {@link #WAIT_AT_SHOOT_MS}.
         */
        @Sorter(sort = 95) public static double SHOT_READY_TIMEOUT_MS = 800;
    }
}
