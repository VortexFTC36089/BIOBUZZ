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

        public static double TRANSFER_TARGET_RPM = 1550;

        public static double TRANSFER_KP = 40.0;
        public static double TRANSFER_KI = 0.0;
        public static double TRANSFER_KD = 0.5;
        public static double TRANSFER_KF = 10.0;

        public static double INTAKE_POWER = 1;

        public static double OUTTAKE_POWER = -0.80;

        public static double TRIGGER_DEADZONE = 0.15;

        public static boolean FULL_BUZZ_ENABLED = true;

        public static boolean FULL_LOCK_ENABLED = true;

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

        public static double JOG_POWER = 0.18;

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
}