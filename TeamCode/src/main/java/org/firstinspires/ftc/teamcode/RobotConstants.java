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

        public static double TRANSFER_TARGET_RPM = 1300;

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
        public static double SHOOTER_CALCULATOR_KP = 0.0265;
        public static double FLYWHEEL_DIAMETER_INCHES = 2.834645669;
        public static double SHOT_EFFICIENCY = 1.0;

        public static final String GATE_SERVO = "outtake_gate";
        public static double GATE_CLOSED_POSITION = .6;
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

        public static double MIN_COMMAND_POWER = SERVO_DEADBAND_POWER + 0.04;

        public static double TARGET_VELOCITY_FILTER_SECONDS = 0.10;

        public static double TARGET_MOVING_THRESHOLD_DEG_SEC = 10.0;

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

        public static double SLOWDOWN_START_DEGREES = 70.0;

        public static double SLOWDOWN_POWER_PER_DEGREE = 0.012;

        public static double KI = 0.0;
        public static double KD = 0.0;
        public static double KV = (1.0 - SERVO_DEADBAND_POWER) / RAD_PER_SEC_AT_FULL_POWER;
        public static double KF = SERVO_DEADBAND_POWER;

        public static double MAX_INTEGRAL = 0.5;

        public static double ANGLE_TOLERANCE_DEGREES = 1.5;

        public static double ANGLE_EXIT_TOLERANCE_DEGREES = 3.5;

        public static double TARGET_HOLD_DEGREES = 0.5;

        public static boolean FREEZE_DURING_SHOT = true;

        public static double STOP_LOOKAHEAD_SECONDS = 0.08;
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
        @Sorter(sort = 61) public static double POINT6_Y = 127;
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
        @Sorter(sort = 6) public static double FIRST_SHOT_P = 0.0245;
        @Sorter(sort = 7) public static double SECOND_SHOT_RPM = 1600;
        @Sorter(sort = 8) public static double SECOND_SHOT_P = 0.025;

        // Garden intake
        @Sorter(sort = 10) public static double POINT1_X = 11;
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
        @Sorter(sort = 31) public static double POINT3_Y = 127;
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
     * <p>TODO(team): no shot value here was measured in this auto. POINT3 and POINT5 are copied
     * from {@link Auto2TipTurretConfig} (same places). The start shot uses spot B of
     * {@link ShooterSettings} (34, 14) and the POINT8 / POINT10 shots use its
     * BOTTOM_ANGLE_SHOOT spot (30, 16, 57 degrees).
     */
    @Configurable
    public static final class ThreeTipHRConfig {
        @Sorter(sort = 0) public static double START_X = 35.037;
        @Sorter(sort = 1) public static double START_Y = 11.2755;
        @Sorter(sort = 2) public static double START_HEADING_DEG = 90;

        @Sorter(sort = 5) public static double FIRST_SHOT_RPM = ShooterSettings.B_RPM;
        @Sorter(sort = 6) public static double FIRST_SHOT_P = ShooterSettings.B_P;

        @Sorter(sort = 7) public static double WAIT_BEFORE_FIRST_SHOT_MS = 500;

        // Corner pick-up.
        @Sorter(sort = 10) public static double POINT1_X = 11;
        @Sorter(sort = 11) public static double POINT1_Y = 15;
        @Sorter(sort = 12) public static double POINT1_HEADING_DEG = 270;
        @Sorter(sort = 13) public static double POINT1_CONTROL1_X = 19.5193;
        @Sorter(sort = 14) public static double POINT1_CONTROL1_Y = 24.9186;

        @Sorter(sort = 20) public static double POINT2_X = 11;
        @Sorter(sort = 21) public static double POINT2_Y = 12;
        @Sorter(sort = 22) public static double POINT2_HEADING_DEG = 270;

        // Shot at the TOP_ANGLE_SHOOT place, turret off.
        @Sorter(sort = 30) public static double POINT3_X = 32;
        @Sorter(sort = 31) public static double POINT3_Y = 128;
        @Sorter(sort = 32) public static double POINT3_HEADING_DEG = 304;
        @Sorter(sort = 33) public static double POINT3_CONTROL1_X = 37.0694;
        @Sorter(sort = 34) public static double POINT3_CONTROL1_Y = 65.8735;
        @Sorter(sort = 35) public static double POINT3_SHOT_RPM = 1775;
        @Sorter(sort = 36) public static double POINT3_SHOT_P = 0.032;

        // Top flower: in at point 4, feed through the open gate at point 5.
        @Sorter(sort = 40) public static double POINT4_X = 52;
        @Sorter(sort = 41) public static double POINT4_Y = 117;
        @Sorter(sort = 42) public static double POINT4_HEADING_DEG = 90;
        @Sorter(sort = 43) public static double POINT4_CONTROL1_X = 51.5532;
        @Sorter(sort = 44) public static double POINT4_CONTROL1_Y = 105.3423;

        @Sorter(sort = 50) public static double POINT5_X = 52;
        @Sorter(sort = 51) public static double POINT5_Y = 125;
        @Sorter(sort = 52) public static double POINT5_HEADING_DEG = 90;
        @Sorter(sort = 53) public static double POINT5_SHOT_RPM = 1650;
        @Sorter(sort = 54) public static double POINT5_SHOT_P = 0.0265;

        // Left flower: point 6 in front of it, point 7 into the wall.
        @Sorter(sort = 60) public static double POINT6_X = 25;
        @Sorter(sort = 61) public static double POINT6_Y = 49;
        @Sorter(sort = 62) public static double POINT6_HEADING_DEG = 180;
        @Sorter(sort = 63) public static double POINT6_CONTROL1_X = 51.8677;
        @Sorter(sort = 64) public static double POINT6_CONTROL1_Y = 107.6063;
        @Sorter(sort = 65) public static double POINT6_CONTROL2_X = 9.6244;
        @Sorter(sort = 66) public static double POINT6_CONTROL2_Y = 88.9256;

        @Sorter(sort = 70) public static double POINT7_X = 16.5;
        @Sorter(sort = 71) public static double POINT7_Y = 49;
        @Sorter(sort = 72) public static double POINT7_HEADING_DEG = 180;

        // Shot at the BOTTOM_ANGLE_SHOOT place.
        @Sorter(sort = 80) public static double POINT8_X = 30;
        @Sorter(sort = 81) public static double POINT8_Y = 16;
        @Sorter(sort = 82) public static double POINT8_HEADING_DEG = 57;
        @Sorter(sort = 83) public static double POINT8_CONTROL1_X = 32.1889;
        @Sorter(sort = 84) public static double POINT8_CONTROL1_Y = 52.7261;
        @Sorter(sort = 85) public static double POINT8_SHOT_RPM = ShooterSettings.BOTTOM_ANGLE_SHOOT_RPM;
        @Sorter(sort = 86) public static double POINT8_SHOT_P = ShooterSettings.BOTTOM_ANGLE_SHOOT_P;

        // Pick-up along the left wall.
        @Sorter(sort = 90) public static double POINT9_X = 11.1348;
        @Sorter(sort = 91) public static double POINT9_Y = 70.1382;
        @Sorter(sort = 92) public static double POINT9_HEADING_DEG = 90;
        @Sorter(sort = 93) public static double POINT9_CONTROL1_X = 10.1958;
        @Sorter(sort = 94) public static double POINT9_CONTROL1_Y = 53.2522;

        // Back to the BOTTOM_ANGLE_SHOOT place for the last shot.
        @Sorter(sort = 100) public static double POINT10_X = 30;
        @Sorter(sort = 101) public static double POINT10_Y = 16;
        @Sorter(sort = 102) public static double POINT10_HEADING_DEG = 57;
        @Sorter(sort = 103) public static double POINT10_SHOT_RPM = ShooterSettings.BOTTOM_ANGLE_SHOOT_RPM;
        @Sorter(sort = 104) public static double POINT10_SHOT_P = ShooterSettings.BOTTOM_ANGLE_SHOOT_P;

        // Park.
        @Sorter(sort = 110) public static double POINT11_X = 10.3901;
        @Sorter(sort = 111) public static double POINT11_Y = 91.0444;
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
        /** First shot only: wait after the gate opens, before the intake and transfer start. */
        @Sorter(sort = 126) public static double FIRST_SHOT_GATE_OPEN_WAIT_MS = 600;
        /** In each shot: how long the intake and transfer feed the balls. */
        @Sorter(sort = 127) public static double SHOOT_FEED_TIME_MS = 600;
        /**
         * Shots at points 3, 8 and 10: how long before the path to the point ends the gate
         * opens. It is an estimate from the distance left and the speed; the telemetry line
         * "Gate opened before arrival" shows the time it really was.
         */
        @Sorter(sort = 128) public static double SHOOT_GATE_OPEN_BEFORE_END_MS = 200;

        /**
         * True drives the long legs (paths 3, 9, 10 and 11) with the robot lined up with its
         * direction of travel, nose first or tail first. A mecanum drive is fastest that way
         * (about 66 in/s) and slowest at an angle (about 45 in/s). False goes back to turning
         * evenly from the start heading to the end heading over the whole path.
         */
        @Sorter(sort = 130) public static boolean FAST_HEADINGS = true;
        /** Part of a fast leg (0 to 1) used at its start to turn to the direction of travel. */
        @Sorter(sort = 131) public static double FAST_TURN_IN_FRACTION = 0.2;
        /** Part of a fast leg (0 to 1) used at its end to turn to the end heading. */
        @Sorter(sort = 132) public static double FAST_TURN_OUT_FRACTION = 0.25;
    }
}
