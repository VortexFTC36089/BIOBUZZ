package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.outtake.ShooterSettings;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.function.DoubleSupplier;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import org.firstinspires.ftc.teamcode.outtake.ShooterCalculator;
import org.firstinspires.ftc.teamcode.outtake.ShooterRPMTable;
import org.firstinspires.ftc.teamcode.outtake.ShooterSettings;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.homing.ChassisAlignTable;
import org.firstinspires.ftc.teamcode.homing.ChassisAligner;
import org.firstinspires.ftc.teamcode.homing.TurretAngleTable;
import org.firstinspires.ftc.teamcode.subsystems.IntakeFullDetector;
import org.firstinspires.ftc.teamcode.misc.FieldDrawing;
import org.firstinspires.ftc.teamcode.misc.RobotBlackboard;
import org.firstinspires.ftc.teamcode.misc.SoloGamepad;
import org.firstinspires.ftc.teamcode.misc.SoloTeleOp;
import org.firstinspires.ftc.teamcode.misc.ToggleButton;

/**
 * Match TeleOp: mecanum drive through Pedro's follower, plus intake, transfer,
 * velocity-controlled dual outtake, two-position servo, and field-aimed turret.
 *
 * <p>Gamepad 1 drives; Gamepad 2 runs the scoring mechanisms. Bindings are
 * listed in {@link #init()} telemetry. Buttons use their PS5 DualSense names.
 * {@link SoloTeleOp} is this same OpMode with both jobs on one controller.
 *
 * <p>Hardware: four mecanum motors and Pinpoint from {@link Constants}, plus
 * the intake, outtake, two-position servo, and two turret servos from
 * {@link RobotConstants}.
 *
 * <p>Do not run path-following (home pose) until Pinpoint and Foresight are
 * tuned. Manual drive still works before that if motor directions are right.
 */
@TeleOp(name = RobotConstants.OpModeNames.MAIN_TELEOP, group = RobotConstants.OpModeGroups.TELEOP)
public class MainTeleOp extends OpMode {

    /**
     * Set to {@code false} to run TeleOp without the turret. While
     * {@code false} the two turret servos and the turret encoder are never
     * touched (no hardware lookup, no power), so TeleOp runs fine without
     * them configured.
     */
    private static final boolean TURRET_ENABLED = true;

    /**
     * Set to {@code true} to bring back the {@code flower} servo on Gamepad 1
     * (Cross = flower up/down). While {@code false} the servo is never touched (no
     * hardware lookup, no position command), so TeleOp runs fine without it
     * configured.
     */
    private static final boolean FLOWER_SERVO_ENABLED = true;

    /**
     * A shooting spot with its own flywheel RPM, Kp and turret direction, set in
     * {@link RobotConstants.ShotSpots}: the four drive-to-pose spots, then the measured spots
     * of {@link ShooterSettings} (A to H on the bottom half, TOP_A to TOP_E on the top half).
     * The values are read every loop so Panels edits apply right away.
     */
    private enum ShotSpot {
        BOTTOM_ANGLE_SHOOT(RobotConstants.Field.BOTTOM_ANGLE_SHOOT,
                () -> RobotConstants.ShotSpots.BOTTOM_ANGLE_SHOOT_RPM,
                () -> RobotConstants.ShotSpots.BOTTOM_ANGLE_SHOOT_KP,
                () -> RobotConstants.ShotSpots.BOTTOM_ANGLE_SHOOT_TURRET),
        TOP_ANGLE_SHOOT(RobotConstants.Field.TOP_ANGLE_SHOOT,
                () -> RobotConstants.ShotSpots.TOP_ANGLE_SHOOT_RPM,
                () -> RobotConstants.ShotSpots.TOP_ANGLE_SHOOT_KP,
                () -> RobotConstants.ShotSpots.TOP_ANGLE_SHOOT_TURRET),
        BOTTOM_SHOOT(RobotConstants.Field.BOTTOM_SHOOT,
                () -> RobotConstants.ShotSpots.BOTTOM_SHOOT_RPM,
                () -> RobotConstants.ShotSpots.BOTTOM_SHOOT_KP,
                () -> RobotConstants.ShotSpots.BOTTOM_SHOOT_TURRET),
        OPPOSE_POSE(RobotConstants.Field.OPPOSE_POSE,
                () -> RobotConstants.ShotSpots.OPPOSE_POSE_RPM,
                () -> RobotConstants.ShotSpots.OPPOSE_POSE_KP,
                () -> RobotConstants.ShotSpots.OPPOSE_POSE_TURRET),
        A(ShooterSettings.A_X, ShooterSettings.A_Y, ShooterSettings.A_HEADING,
                () -> RobotConstants.ShotSpots.A_RPM,
                () -> RobotConstants.ShotSpots.A_KP,
                () -> RobotConstants.ShotSpots.A_TURRET),
        B(ShooterSettings.B_X, ShooterSettings.B_Y, ShooterSettings.B_HEADING,
                () -> RobotConstants.ShotSpots.B_RPM,
                () -> RobotConstants.ShotSpots.B_KP,
                () -> RobotConstants.ShotSpots.B_TURRET),
        C(ShooterSettings.C_X, ShooterSettings.C_Y, ShooterSettings.C_HEADING,
                () -> RobotConstants.ShotSpots.C_RPM,
                () -> RobotConstants.ShotSpots.C_KP,
                () -> RobotConstants.ShotSpots.C_TURRET),
        D(ShooterSettings.D_X, ShooterSettings.D_Y, ShooterSettings.D_HEADING,
                () -> RobotConstants.ShotSpots.D_RPM,
                () -> RobotConstants.ShotSpots.D_KP,
                () -> RobotConstants.ShotSpots.D_TURRET),
        E(ShooterSettings.E_X, ShooterSettings.E_Y, ShooterSettings.E_HEADING,
                () -> RobotConstants.ShotSpots.E_RPM,
                () -> RobotConstants.ShotSpots.E_KP,
                () -> RobotConstants.ShotSpots.E_TURRET),
        F(ShooterSettings.F_X, ShooterSettings.F_Y, ShooterSettings.F_HEADING,
                () -> RobotConstants.ShotSpots.F_RPM,
                () -> RobotConstants.ShotSpots.F_KP,
                () -> RobotConstants.ShotSpots.F_TURRET),
        G(ShooterSettings.G_X, ShooterSettings.G_Y, ShooterSettings.G_HEADING,
                () -> RobotConstants.ShotSpots.G_RPM,
                () -> RobotConstants.ShotSpots.G_KP,
                () -> RobotConstants.ShotSpots.G_TURRET),
        H(ShooterSettings.H_X, ShooterSettings.H_Y, ShooterSettings.H_HEADING,
                () -> RobotConstants.ShotSpots.H_RPM,
                () -> RobotConstants.ShotSpots.H_KP,
                () -> RobotConstants.ShotSpots.H_TURRET),
        TOP_A(ShooterSettings.TOP_A_X, ShooterSettings.TOP_A_Y, ShooterSettings.TOP_A_HEADING,
                () -> RobotConstants.ShotSpots.TOP_A_RPM,
                () -> RobotConstants.ShotSpots.TOP_A_KP,
                () -> RobotConstants.ShotSpots.TOP_A_TURRET),
        TOP_B(ShooterSettings.TOP_B_X, ShooterSettings.TOP_B_Y, ShooterSettings.TOP_B_HEADING,
                () -> RobotConstants.ShotSpots.TOP_B_RPM,
                () -> RobotConstants.ShotSpots.TOP_B_KP,
                () -> RobotConstants.ShotSpots.TOP_B_TURRET),
        TOP_C(ShooterSettings.TOP_C_X, ShooterSettings.TOP_C_Y, ShooterSettings.TOP_C_HEADING,
                () -> RobotConstants.ShotSpots.TOP_C_RPM,
                () -> RobotConstants.ShotSpots.TOP_C_KP,
                () -> RobotConstants.ShotSpots.TOP_C_TURRET),
        TOP_D(ShooterSettings.TOP_D_X, ShooterSettings.TOP_D_Y, ShooterSettings.TOP_D_HEADING,
                () -> RobotConstants.ShotSpots.TOP_D_RPM,
                () -> RobotConstants.ShotSpots.TOP_D_KP,
                () -> RobotConstants.ShotSpots.TOP_D_TURRET),
        TOP_E(ShooterSettings.TOP_E_X, ShooterSettings.TOP_E_Y, ShooterSettings.TOP_E_HEADING,
                () -> RobotConstants.ShotSpots.TOP_E_RPM,
                () -> RobotConstants.ShotSpots.TOP_E_KP,
                () -> RobotConstants.ShotSpots.TOP_E_TURRET);

        final Pose pose;
        final DoubleSupplier rpm;
        final DoubleSupplier kp;
        /** Direction the turret points when the balls score, field degrees; NaN = not set. */
        final DoubleSupplier turret;

        ShotSpot(Pose pose, DoubleSupplier rpm, DoubleSupplier kp, DoubleSupplier turret) {
            this.pose = pose;
            this.rpm = rpm;
            this.kp = kp;
            this.turret = turret;
        }

        ShotSpot(double x, double y, double headingDegrees,
                 DoubleSupplier rpm, DoubleSupplier kp, DoubleSupplier turret) {
            this(new Pose(x, y, Math.toRadians(headingDegrees)), rpm, kp, turret);
        }

        /** @return true when the spot has a place on the field (unused spares are at 0, 0) */
        boolean hasPlace() {
            return !(pose.x() == 0.0 && pose.y() == 0.0);
        }

        /** @return true when the spot has its own RPM (0 means "use the table") */
        boolean hasRpm() {
            return rpm.getAsDouble() > 0.0;
        }

        /** @return true when the spot has its own turret direction */
        boolean hasTurret() {
            return !Double.isNaN(turret.getAsDouble());
        }

        /** @return true when the spot is on the top half, where the top hive side is the target */
        boolean isTop() {
            return pose.y() >= RobotConstants.Turret.SIDE_SWITCH_Y_INCHES;
        }

        /** @return the spot's turret correction in degrees (see {@link TurretAngleTable}), or NaN */
        double turretCorrectionDegrees() {
            return TurretAngleTable.spotCorrectionDegrees(pose.x(), pose.y(),
                    Math.toDegrees(pose.heading()), turret.getAsDouble());
        }
    }

    /**
     * A near spot is kept this much (inches) past
     * {@link RobotConstants.ShotSpots#RELEASE_DISTANCE_INCHES}, so a robot parked on the edge
     * does not switch between the spot and the tables every loop.
     */
    private static final double NEAR_SPOT_KEEP_INCHES = 1.0;

    private Follower follower;
    private TurretSubsystem turret;
    /** The camera. Always built; it does nothing if no Limelight is in the robot configuration. */
    private LimelightSubsystem limelight;
    protected IntakeSubsystem intake;
    protected OuttakeSubsystem outtake;
    private Servo servo;

    /**
     * The controllers the buttons are read from: {@code driverPad} for every Gamepad 1
     * button and {@code operatorPad} for every Gamepad 2 button. {@link #readGamepads()}
     * sets them at the start of each loop. Here they are the real gamepad1 and gamepad2.
     * {@link SoloTeleOp} fills both from one controller instead, so a new button read
     * here must also be added to {@link SoloGamepad}.
     */
    protected Gamepad driverPad;
    protected Gamepad operatorPad;

    private final ToggleButton fieldCentricToggle = new ToggleButton();
    private final ToggleButton homeToggle = new ToggleButton();
    private final ToggleButton opposeToggle = new ToggleButton();
    private final ToggleButton flowerSpotToggle = new ToggleButton();
    private final ToggleButton nearestShotToggle = new ToggleButton();
    private final ToggleButton topAngleShootToggle = new ToggleButton();
    private final ToggleButton bottomAngleShootToggle = new ToggleButton();
    private final ToggleButton speedUpToggle = new ToggleButton();
    private final ToggleButton speedDownToggle = new ToggleButton();
    private final ToggleButton backToggle = new ToggleButton();
    private final ToggleButton menuResetToggle = new ToggleButton();
    private final ToggleButton servoToggle = new ToggleButton();
    private final ToggleButton turretHiveToggle = new ToggleButton();
    private final ToggleButton turretForwardToggle = new ToggleButton();
    private final ToggleButton alignToggle = new ToggleButton();
    /** Triangle last loop, for the hold-to-align press edge (FOLLOWER_HOLD_ENABLED). */
    private boolean alignButtonWasDown;
    /** True while align is a follower hold (decided when Triangle was pressed). */
    private boolean alignUsesHold;
    /** The heading the follower is holding while aligning, radians. */
    private double alignHoldHeadingRad;
    /** Turns the chassis toward the hive while {@link #aligning} (Gamepad 1 Triangle). */
    private final ChassisAligner chassisAligner = new ChassisAligner();
    private boolean aligning;
    /** True while chassis align is holding the turret straight and must give it back. */
    private boolean turretHeldByAlign;
    private TurretSubsystem.TurretMode turretModeBeforeAlign;
    /** True while Gamepad 2 Dpad Left/Right was jogging the turret on the last loop. */
    private boolean turretJogging;

    /** Length of the vibration on both gamepads when the intake becomes full (4 balls). */
    private static final int INTAKE_FULL_RUMBLE_MS = 500;
    /** Watches the intake motor current and tells when the intake is full. */
    private final IntakeFullDetector intakeFull = new IntakeFullDetector();
    /** How many times the gamepads have vibrated for a full intake since Init. */
    private int intakeFullBuzzCount;
    /**
     * True from the moment the intake became full (4 balls) until the balls start leaving:
     * a shot starts, the gate is opened by hand, or the intake is reversed. While true the
     * intake button does nothing (see {@link #intakeIsLocked()}).
     */
    private boolean intakeLocked;

    /** Length of the vibration on both gamepads when the turret becomes aimed at the hive. */
    private static final int AIMED_RUMBLE_MS = 300;
    /**
     * The turret must be off target this long before the next vibration. Stops the
     * controller buzzing over and over when the aim flickers while the robot drives.
     */
    private static final double AIMED_RUMBLE_REARM_MS = 400.0;
    /** True once the gamepads have vibrated for the current time on target. */
    private boolean aimedRumbleDone;
    /** Time since the turret was last aimed at the hive. */
    private final ElapsedTime notAimedTimer = new ElapsedTime();
    /**
     * Every motor port and its encoder count at Init. The init screen uses it to show
     * which port's count changes when the turret is turned by hand, which is the port
     * {@link RobotConstants.Turret#ENCODER_PORT} must name.
     */
    private final Map<String, DcMotorEx> encoderPorts = new LinkedHashMap<>();
    private final Map<String, Integer> encoderPortStartTicks = new HashMap<>();

    private boolean fieldCentric;
    private double fieldCentricOffsetRad;
    private boolean drivingToPose;
    /**
     * True while a drive to a flower spot (Gamepad 1 R1) is running: the flower ramp goes to
     * FLOWER_DOWN once the robot arrives. Cleared when the drive is cancelled.
     */
    private boolean flowerLowerPending;
    /**
     * Spot picked with a drive-to-pose button, or {@code null}. Its RPM and Kp are used from
     * the button press on, while the calculator is switched off.
     */
    private ShotSpot shotSpot;
    /** Spot with values of its own that the robot is near right now, or {@code null}. */
    private ShotSpot nearSpot;
    /** Last {@link ShooterCalculator} result, for telemetry. */
    private double calculatorDistanceInches;
    private double calculatorRpm;
    private boolean calculatorTargetIsRed;
    /** True when the calculator had no valid shot and the table RPM was used instead. */
    private boolean calculatorFellBack;
    private boolean flowerIsDown;
    private Command activeShoot;
    private double speedMultiplier = RobotConstants.Drive.DEFAULT_SPEED_MULTIPLIER;
    /**
     * True while the follower is holding the robot in place for a shot (see
     * {@link RobotConstants.Drive#HOLD_WHILE_SHOOTING}). The sticks do not drive meanwhile.
     */
    private boolean shotHolding;
    /** Time since Play, for the TIME LEFT line of the driver screen. */
    private final ElapsedTime matchTimer = new ElapsedTime();

    private long lastLoopNanos;

    /** Pose the follower was told it starts at, and where that pose came from. */
    private Pose startPose;
    private String startPoseSource = "";

    /**
     * Where the turret zero came from if it was NOT taken on this init screen
     * ("the last autonomous" or "the last TeleOp"), or {@code null} if the turret
     * was zeroed where it points now.
     */
    private String turretZeroKeptFrom;

    /**
     * Builds the follower and intake. Drive commands start in {@link #loop()}
     * because Pedro 3 TeleOp docs use {@code follower.manual()} there, not a
     * separate {@code startTeleopDrive()} call.
     */
    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);

        // Start from where autonomous ended if one just ran, otherwise from the
        // default start pose. The turret aims from this pose all match.
        Pose autoPose = RobotBlackboard.getPose(blackboard, RobotBlackboard.LAST_AUTO_POSE);
        if (autoPose != null) {
            applyStartPose(autoPose, "FROM AUTO");
        } else {
            // No unused autonomous pose: none has run, or a TeleOp already used it.
            applyStartPose(RobotConstants.Field.START_POSE, "DEFAULT START (no saved auto pose)");
        }

        fieldCentric = false;
        fieldCentricOffsetRad = 0.0;

        intake = new IntakeSubsystem(hardwareMap);
        outtake = new OuttakeSubsystem(hardwareMap);

        // Two-position servo, toggled with Gamepad 1 Cross. Start at FLOWER_UP.
        // Skipped entirely while FLOWER_SERVO_ENABLED is false.
        flowerIsDown = false;
        if (FLOWER_SERVO_ENABLED) {
            servo = hardwareMap.get(Servo.class, RobotConstants.FlowerRamp.NAME);
            servo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP);
        } else {
            servo = null;
        }

        // Turret aims continuously at the hive using the follower's pose, and
        // picks the top or bottom hive side from the robot's Y position. The
        // constructor zeroes the through-bore encoder here. That zero is only
        // kept when no autonomous has just run (see below); then the turret
        // must be pointing straight forward right now (or press Gamepad 2 Triangle on
        // the init screen once it is). Must be built AFTER the follower and the
        // intake, because the encoder is read through one of their motor ports
        // (Turret.ENCODER_PORT). Skipped entirely while TURRET_ENABLED is false.
        turretZeroKeptFrom = null;
        if (TURRET_ENABLED) {
            turret = new TurretSubsystem(hardwareMap);
            turret.setMode(TurretSubsystem.TurretMode.TRACKING);
            rememberEncoderCounts();
        } else {
            turret = null;
        }
        // Coming straight from autonomous: keep the turret zero that autonomous
        // recorded instead of the one just taken, because the turret may have
        // moved during autonomous and nobody may touch the robot in between.
        if (autoPose != null) {
            restoreTurretZero(
                    RobotBlackboard.getInteger(blackboard, RobotBlackboard.LAST_AUTO_TURRET_ZERO_TICKS),
                    "the last autonomous"
            );
        }

        // Limelight: only looked up and asked for frames here. Its servo is not moved until Play.
        limelight = new LimelightSubsystem(hardwareMap);

        drivingToPose = false;
        shotSpot = null;
        nearSpot = null;
        aligning = false;
        shotHolding = false;
        FieldDrawing.reset();
        turretHeldByAlign = false;
        speedMultiplier = RobotConstants.Drive.DEFAULT_SPEED_MULTIPLIER;

        // Not needed until loop(), but this way the two pads are never null.
        readGamepads();

        writeInitTelemetry();
    }

    /**
     * Runs repeatedly between Init and Play. Nothing moves here: the turret
     * servos are still unpowered, so the turret can be turned by hand.
     *
     * <p>Shows the start pose the turret will aim from and the LIVE turret
     * angle and encoder ticks, so the encoder can be checked before the servos
     * get power. No buttons do anything here: the start pose and the turret
     * zero come from the autonomous that just ran, or (TeleOp started on its
     * own) the default start pose and the turret zeroed where it points at Init.
     */
    @Override
    public void init_loop() {
        if (turret != null) {
            // Read-only: updates the angle and ticks without powering the servos.
            turret.refresh();
        }

        writeInitTelemetry();
    }

    /**
     * Records the encoder count of every configured motor port, so the init screen can
     * show which counts change afterwards. Read-only; nothing is commanded.
     */
    private void rememberEncoderCounts() {
        encoderPorts.clear();
        encoderPortStartTicks.clear();
        for (DcMotorEx motor : hardwareMap.getAll(DcMotorEx.class)) {
            Set<String> names = hardwareMap.getNamesOf(motor);
            if (names.isEmpty()) {
                continue;
            }
            String name = names.iterator().next();
            encoderPorts.put(name, motor);
            encoderPortStartTicks.put(name, motor.getCurrentPosition());
        }
    }

    /**
     * Init-screen check that {@link RobotConstants.Turret#ENCODER_PORT} names the port
     * the turret encoder is really plugged into. Nothing is powered in Init, so the only
     * count that changes when the turret is turned by hand is the turret encoder's.
     */
    private void addEncoderPortCheck() {
        String turretPort = RobotConstants.Turret.ENCODER_PORT;
        StringBuilder moving = new StringBuilder();
        boolean turretPortMoving = false;
        for (Map.Entry<String, DcMotorEx> port : encoderPorts.entrySet()) {
            int moved = port.getValue().getCurrentPosition() - encoderPortStartTicks.get(port.getKey());
            if (Math.abs(moved) >= RobotConstants.Turret.ENCODER_STALL_MIN_TICKS) {
                if (moving.length() > 0) {
                    moving.append(", ");
                }
                moving.append(port.getKey()).append(" (").append(moved).append(")");
                if (port.getKey().equals(turretPort)) {
                    turretPortMoving = true;
                }
            }
        }
        telemetry.addData("Turret encoder is read from port", "'%s'", turretPort);
        telemetry.addData("Ports whose count changed since Init",
                moving.length() > 0 ? moving.toString() : "none yet (turn the turret by hand)");
        if (turretPortMoving) {
            telemetry.addLine("  OK: the turret encoder is counting on '" + turretPort + "'.");
        } else if (moving.length() > 0) {
            telemetry.addLine("  !! WRONG PORT: you turned the turret and '" + turretPort + "' did not count."
                    + " Set Turret.ENCODER_PORT in RobotConstants to the port listed above,"
                    + " or the turret will not aim.");
        } else {
            telemetry.addLine("  Check 0: turn the turret by hand. '" + turretPort + "' must show up above."
                    + " If nothing shows up, the encoder cable is not in any motor port's encoder socket.");
        }
    }

    /**
     * Brings back a turret zero saved by an earlier OpMode, so the turret does not
     * have to be pointing forward now. Does nothing if there is no saved zero.
     *
     * @param zeroTicks saved encoder count that means straight forward, or null
     * @param from      short label shown on the Driver Station
     */
    private void restoreTurretZero(Integer zeroTicks, String from) {
        if (turret != null && zeroTicks != null) {
            turret.restoreZero(zeroTicks);
            turretZeroKeptFrom = from;
        }
    }

    /**
     * Tells the follower (and so the turret) where the robot is starting.
     *
     * @param pose   field pose to start from
     * @param source short label shown on the Driver Station
     */
    private void applyStartPose(Pose pose, String source) {
        follower.setPose(pose);
        startPose = pose;
        startPoseSource = source;
    }

    /**
     * Init screen: start pose, live turret readout, then the button list.
     * Called every init_loop because telemetry is cleared on each update.
     */
    private void writeInitTelemetry() {
        telemetry.addLine(displayName() + " ready");
        telemetry.addData("Start pose", startPoseSource);
        telemetry.addData("Start X / Y / Heading", "%.1f in / %.1f in / %.1f deg",
                startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
        if (turret != null) {
            addEncoderPortCheck();
            telemetry.addData("Turret measuredAngleDeg (live)", "%.1f", turret.getCurrentAngleDegrees());
            // Field angle the turret points at, from the start heading (90 = facing the hive).
            double globalDeg = (turret.getCurrentAngleDegrees() + Math.toDegrees(startPose.heading())) % 360.0;
            telemetry.addData("Turret GLOBAL angle (live)", "%.1f deg on field (turret + start heading)",
                    globalDeg < 0.0 ? globalDeg + 360.0 : globalDeg);
            telemetry.addData("Turret ticks since zero (live)", turret.getTicksSinceZero());
            telemetry.addLine(turretZeroKeptFrom != null
                    ? "  Turret zero KEPT from " + turretZeroKeptFrom + ": a non-zero angle is correct."
                    : "  Turret zero taken at Init: it must have been pointing straight forward then.");
            telemetry.addLine("  Check 1: turn the TURRET LEFT by hand (counterclockwise from above), angle must go UP."
                    + " If it goes DOWN, flip Turret.ENCODER_REVERSED.");
            telemetry.addLine("  Check 2: turn the TURRET ONE FULL TURN by hand, angle must read 360."
                    + " If not, set Turret.ENCODER_TO_TURRET_RATIO to 8192 / (ticks since zero).");
            telemetry.addLine("  Check 3: turn the ROBOT LEFT by hand, Heading (deg) after Play must go UP.");
            telemetry.addLine("  The turret starts moving by itself when you press Play. Hands clear.");
        } else {
            telemetry.addLine("Turret: DISABLED (TURRET_ENABLED = false)");
        }
        limelight.addInitStatus(telemetry);
        addControlsHelp(FLOWER_SERVO_ENABLED, turret != null);
        if (RobotConstants.Drive.HOLD_WHILE_SHOOTING) {
            telemetry.addLine("The robot HOLDS its place while a shot runs and the drive sticks"
                    + " are centred  |  any stick drives");
        }
        addGamepadStatus();
        telemetry.update();
    }

    // ---- Controllers: the methods SoloTeleOp replaces to use one controller ----

    /** Name shown at the top of the init screen. */
    protected String displayName() {
        return RobotConstants.OpModeNames.MAIN_TELEOP;
    }

    /**
     * Picks the controllers this loop's buttons are read from. Called first thing in
     * {@link #loop()}, before any button is read.
     */
    protected void readGamepads() {
        driverPad = gamepad1;
        operatorPad = gamepad2;
    }

    /**
     * Init-screen list of what every button does.
     *
     * @param flowerServo   whether the flower servo is in use
     * @param turretPresent whether the turret is in use
     */
    protected void addControlsHelp(boolean flowerServo, boolean turretPresent) {
        telemetry.addLine("G1: LX/LY drive, RX turn (robot-centric)");
        telemetry.addLine("G1: Dpad Up/Down = speed +/-");
        telemetry.addLine("G1: Dpad Left = drive to top angle shot  |  Dpad Right = bottom angle shot");
        telemetry.addLine("G1: Circle = drive to bottom shooting spot  |  Square = drive to opposite pose  |  any stick cancels"
                + (flowerServo ? "  |  Cross = flower up/down  |  R1 = drive to nearest flower, then lower ramp" : ""));
        telemetry.addLine("G1: L1 = drive to the NEAREST shooting spot  |  any stick cancels");
        telemetry.addLine("G1: Triangle = align chassis to the hive on/off  |  turn stick cancels");
        telemetry.addLine("G1: Share = take X and Y from the hive AprilTags (Limelight)"
                + "  |  Options = reset the pose to the Menu point");
        telemetry.addLine("G2: Cross hold = intake  |  Triangle hold = reverse intake");
        telemetry.addLine("G2: Square hold = transfer  |  Circle hold = reverse transfer");
        telemetry.addLine("G2: L2 hold = open gate  |  R1 hold = shoot balls");
        telemetry.addLine("G1 and G2 vibrate when the intake is full (4 balls)."
                + (RobotConstants.Intake.FULL_LOCK_ENABLED
                ? " The intake button then does nothing until you shoot"
                : " The intake button keeps working"));
        telemetry.addLine("Outtake flywheels run the whole time after Play");
        if (turretPresent) {
            telemetry.addLine("Turret tracks the HIVE from Play on (top/bottom side picked from the robot's Y)");
            telemetry.addLine("G1 and G2 vibrate when the turret is aimed at the hive");
            telemetry.addLine("G2: Dpad Down = TRACK the hive");
            telemetry.addLine("G2: Dpad Up = turret faces STRAIGHT AHEAD on the robot");
            telemetry.addLine("G2: Dpad Left/Right HOLD = move turret left/right by hand, stops where released"
                    + " (Dpad LEFT must turn it LEFT and make the angle go UP)");
        }
    }

    /**
     * Shows whether the controllers this OpMode needs are connected. Used on the init
     * screen and in every loop's telemetry.
     */
    protected void addGamepadStatus() {
        telemetry.addData("Gamepad 2", gamepad2.getGamepadId() == Gamepad.ID_UNASSOCIATED
                ? "NOT CONNECTED (press Options+Circle on it)" : "connected");
    }

    /** Button that turns chassis align on, shown on the driving screen while it is off. */
    protected String alignButtonName() {
        return "G1 Triangle";
    }

    /**
     * Extra line just above the turret readout on the driving screen. Nothing here: the
     * turret readout already names this OpMode's buttons. {@link SoloTeleOp} uses it to
     * say where those buttons are on its one controller.
     */
    protected void addTurretButtonNote() {
    }

    /**
     * Resets the loop timer when the driver presses Play so the time spent
     * sitting in init does not show up on the first loop.
     *
     * <p>The turret is NOT re-zeroed here. Its zero came from the autonomous
     * that just ran, or was taken at Init. The encoder has been counting ever
     * since, so a turret that moved in between is still measured correctly.
     */
    @Override
    public void start() {
        lastLoopNanos = System.nanoTime();
        intakeLocked = false;
        aimedRumbleDone = false;
        notAimedTimer.reset();
        shotHolding = false;
        matchTimer.reset();
        // TeleOp started on its own (no autonomous zero was kept): turn the turret to its
        // start angle and hold it until the first shot or Gamepad 2 Dpad Down / Up.
        // Straight after an autonomous the turret keeps tracking instead.
        if (turret != null && turretZeroKeptFrom == null) {
            turret.holdStartAngle();
        }
        // The autonomous pose has now been used. Clear it so a later practice
        // TeleOp does not silently start from an old autonomous end pose.
        blackboard.remove(RobotBlackboard.LAST_AUTO_POSE);
        blackboard.remove(RobotBlackboard.LAST_AUTO_TURRET_ZERO_TICKS);
    }

    /**
     * Reads gamepads, commands drive and intake, then updates hardware.
     */
    @Override
    public void loop() {
        // ---- Read gamepad ----
        // driverPad = Gamepad 1 and operatorPad = Gamepad 2 from here on.
        readGamepads();

        // Gamepad stick signs:
        // forward = -left_y (up on the stick is negative in FTC),
        // strafe  = -left_x (left on the stick -> +Y left in Pedro),
        // turn    = -right_x (right on the stick -> clockwise / -heading).
        double forward = -driverPad.left_stick_y;
        double strafe = -driverPad.left_stick_x;
        double turn = -driverPad.right_stick_x;

        // Adjust speed multiplier with D-pad Up (+10%) and D-pad Down (-10%).
        if (speedUpToggle.update(driverPad.dpad_up)) {
            speedMultiplier = Math.min(
                    RobotConstants.Drive.MAX_SPEED_MULTIPLIER,
                    speedMultiplier + RobotConstants.Drive.SPEED_STEP
            );
        }
        if (speedDownToggle.update(driverPad.dpad_down)) {
            speedMultiplier = Math.max(
                    RobotConstants.Drive.MIN_SPEED_MULTIPLIER,
                    speedMultiplier - RobotConstants.Drive.SPEED_STEP
            );
        }



        // Check for driver cancel BEFORE scaling by speedMultiplier so the stick
        // cancel threshold stays the same at low speed settings.
        boolean sticksMoved = driverIsMoving(forward, strafe, turn);
        if (drivingToPose && sticksMoved) {
            drivingToPose = false;
            flowerLowerPending = false;
        }

        // ---- Chassis align to the hive (Gamepad 1 Triangle) ----
        // NEW (FOLLOWER_HOLD_ENABLED): hold Triangle. OLD (OLD_ALIGN_ENABLED): Triangle toggles;
        // the left stick still drives while aligning and the turn stick hands control back.
        // Checked here, before speed scaling, like the cancel above.
        if (RobotConstants.ChassisAlign.FOLLOWER_HOLD_ENABLED) {
            // NEW method, hold Triangle: the follower holds the spot and the aim heading. Let
            // go and the sticks drive again. A press starts it only on the press itself, so an
            // automation that cancels align while Triangle is still down is not undone.
            boolean down = driverPad.triangle;
            if (down && !alignButtonWasDown) {
                startAlign(true);
            } else if (!down && aligning) {
                stopAlign();
            }
            alignButtonWasDown = down;
        } else if (RobotConstants.ChassisAlign.OLD_ALIGN_ENABLED) {
            // OLD method: Triangle toggles, the turn stick cancels.
            if (alignToggle.update(driverPad.triangle)) {
                if (aligning) {
                    stopAlign();
                } else {
                    startAlign(false);
                }
            } else if (aligning
                    && Math.abs(turn) > RobotConstants.Drive.AUTOMATION_CANCEL_DEADZONE) {
                stopAlign();
            }
        } else if (aligning) {
            // Both methods were switched off in Panels while aligning.
            stopAlign();
        }

        forward *= speedMultiplier;
        strafe *= speedMultiplier;
        turn *= speedMultiplier;

        // Share (labeled Create on a PS5 controller) relocalizes from the Limelight: X and Y
        // come from the hive AprilTags, the heading stays the Pinpoint's. With no tag in view
        // nothing changes. Without a Limelight on the robot, Share resets the pose to its
        // fixed point as before. Menu (Options) always resets to its fixed point, see
        // RobotConstants.ResetPoints.
        // Cancel automation first so it cannot immediately drive away from the new pose.
        boolean resetShare = backToggle.update(driverPad.share);
        boolean resetMenu = menuResetToggle.update(driverPad.options);
        if (resetShare && limelight.isPresent()) {
            resetShare = false;
            relocalizeFromLimelight();
        }
        if (resetShare || resetMenu) {
            stopAlign();
            drivingToPose = false;
            flowerLowerPending = false;
            // A hold for the shot was for the old pose: it is taken again below, at the new one.
            shotHolding = false;
            follower.setPose(resetShare
                    ? RobotConstants.ResetPoints.sharePose()
                    : RobotConstants.ResetPoints.menuPose());
            follower.manual(0.0, 0.0, 0.0);
            fieldCentricOffsetRad = 0.0;
            // What the camera knew belonged to the old pose.
            limelight.onPoseReset(null);
        }

        // ---- Optional drive-to-pose (each button needs its OWN edge detector) ----
        // A spot with its own RPM in ShotSpots also switches the flywheels to it.
        // Gamepad 1 D-pad Left/Right: drive to the top/bottom angle-shot pose.
        if (topAngleShootToggle.update(driverPad.dpad_left)) {
            stopAlign();
            startDriveToShot(ShotSpot.TOP_ANGLE_SHOOT);
        }
        if (bottomAngleShootToggle.update(driverPad.dpad_right)) {
            stopAlign();
            startDriveToShot(ShotSpot.BOTTOM_ANGLE_SHOOT);
        }

        // Gamepad 1 Circle: drive to the bottom shooting spot.
        if (homeToggle.update(driverPad.circle)) {
            stopAlign();
            startDriveToShot(ShotSpot.BOTTOM_SHOOT);
        }

        // Gamepad 1 Square: drive to the opposite start pose.
        if (opposeToggle.update(driverPad.square)) {
            stopAlign();
            startDriveToShot(ShotSpot.OPPOSE_POSE);
        }

        // Gamepad 1 L1: drive to the nearest shooting spot of ShooterSettings.
        if (nearestShotToggle.update(driverPad.left_bumper)) {
            stopAlign();
            startDriveToShot(nearestShotSpot(follower.pose()));
        }

        // Gamepad 1 R1: drive to the nearest flower spot, then lower the flower ramp (B).
        if (flowerSpotToggle.update(driverPad.right_bumper)) {
            Pose flowerPose = nearestFlowerPose(follower.pose());
            if (flowerPose != null) {
                stopAlign();
                startDriveToPose(flowerPose);
                if (drivingToPose) {
                    flowerLowerPending = true;
                } else {
                    // Already there: nothing to wait for.
                    flowerLowerPending = false;
                    flowerIsDown = true;
                }
            }
        }

        // ---- Drive ----
        // Hold the robot in place for a shot while the sticks are centred (HOLD_WHILE_SHOOTING).
        updateShotHold(sticksMoved);
        if (drivingToPose) {
            if (!follower.isBusy()) {
                drivingToPose = false;
                follower.manual(0.0, 0.0, 0.0);
                if (flowerLowerPending) {
                    // Arrived at the flower spot: only now lower the ramp (FLOWER_DOWN).
                    flowerLowerPending = false;
                    flowerIsDown = true;
                }
            }
        } else {
            if (aligning && alignUsesHold) {
                // The follower is holding the pose set in startAlign(): no stick drive.
            } else if (shotHolding) {
                // The follower is holding the pose set in updateShotHold(): no stick drive.
            } else {
                if (aligning) {
                    // Not scaled by the speed multiplier: a scaled-down turn could be too weak to move.
                    turn = chassisAligner.turnPower(follower.pose());
                }
                commandManualDrive(forward, strafe, turn);
            }
        }

        // ---- Flower ramp servo (Gamepad 1 Cross toggles up/down) ----
        if (servo != null) {
            if (servoToggle.update(driverPad.cross)) {
                flowerIsDown = !flowerIsDown;
            }
            // Sent every loop so a position edited in Panels moves the servo right away.
            servo.setPosition(flowerIsDown
                    ? RobotConstants.FlowerRamp.FLOWER_DOWN
                    : RobotConstants.FlowerRamp.FLOWER_UP);
        }

        // ---- Shoot balls (Gamepad 2 R1, the right bumper) ----
        // Fires at once and keeps feeding while held. Face buttons and L2 are ignored while
        // shooting, and releasing R1 cancels the sequence, stops the feed and closes the gate.
        boolean shootPressed = operatorPad.right_bumper;
        boolean shooting = isShootActive();
        if (shootPressed && !shooting) {
            activeShoot = shootBalls();
            schedule(activeShoot);
            shooting = true;
            // The balls are leaving: the intake button works again.
            intakeLocked = false;
        } else if (!shootPressed && shooting) {
            Scheduler.cancel(activeShoot);
            intake.stop();
            outtake.setGateOpen(false);
            setTurretShotFreeze(false);
            shooting = false;
        }

        // ---- Intake / outtake ----
        // Flywheels stay on for the whole TeleOp, including during shoot. Their RPM
        // follows the distance to the hive from ShooterCalculator physics. With the
        // calculator switched off it follows the measured ShooterRPMTable instead, except
        // near a shot spot (or after its drive-to-pose button) that has its own RPM set.
        if (shotSpot != null && !drivingToPose
                && follower.pose().distance(shotSpot.pose)
                > RobotConstants.ShotSpots.RELEASE_DISTANCE_INCHES) {
            shotSpot = null;
        }
        nearSpot = findNearSpot(follower.pose());
        ShotSpot flywheelSpot = flywheelSpot();
        double[] flywheelOverride = flywheelOverride();
        // The pose the distance to the hive is taken from: the Limelight's while it sees a hive
        // tag (so the RPM follows the camera's distance), the odometry pose otherwise.
        Pose shooterPose = limelight.shooterPose(follower.pose());
        if (flywheelOverride != null) {
            outtake.outtakeAt(flywheelOverride[0], flywheelOverride[1]);
        } else if (usingShooterCalculator()) {
            // Shot spots do not change the flywheels while the calculator is in use.
            outtake.outtakeAt(calculatorRpmFor(shooterPose),
                    RobotConstants.Outtake.SHOOTER_CALCULATOR_KP);
        } else if (flywheelSpot != null) {
            outtake.outtakeAt(flywheelSpot.rpm.getAsDouble(), flywheelSpot.kp.getAsDouble());
        } else {
            outtake.outtakeFrom(shooterPose);
        }
        if (!shooting) {
            boolean gateHeld = operatorPad.left_trigger > RobotConstants.Intake.TRIGGER_DEADZONE;
            if (gateHeld) {
                // A shot by hand: the balls are leaving, and the intake is needed to feed them.
                intakeLocked = false;
            }
            updateIntakeFromGamepad();
            outtake.setGateOpen(gateHeld);
            // A shot by hand (L2) also holds the turret still while the gate is open.
            setTurretShotFreeze(gateHeld);
        }

        // ---- Turret target / override selection ----
        if (turret != null) {
            updateTurretFromGamepad();
            // Near a shot spot with its own turret direction: that spot's correction alone.
            ShotSpot turretSpot = turretSpot();
            turret.setSpotCorrectionDegrees(turretSpot != null
                    ? turretSpot.turretCorrectionDegrees() : Double.NaN);
        }

        // ---- Hardware write ----
        Scheduler.execute();
        intake.update();
        outtake.update();
        // After both updates, so it sees this loop's intake state and gate. Before the
        // follower, so the few milliseconds the current reading takes do not come between
        // reading the pose and aiming the turret.
        updateIntakeFullBuzz();
        follower.update();
        // Limelight: point the camera at the hive side the turret aims at (the side on the
        // robot's half of the field without a turret) and take in its newest frame.
        Pose odometryPose = follower.pose();
        boolean topSide = turret != null
                ? turret.isAimingAtTopSide()
                : odometryPose.y() >= RobotConstants.Turret.SIDE_SWITCH_Y_INCHES;
        limelight.update(odometryPose,
                topSide ? RobotConstants.Turret.TOP_TARGET_X_INCHES
                        : RobotConstants.Turret.BOTTOM_TARGET_X_INCHES,
                topSide ? RobotConstants.Turret.TOP_TARGET_Y_INCHES
                        : RobotConstants.Turret.BOTTOM_TARGET_Y_INCHES);
        // Aim with the freshest localizer pose, every loop, no blocking. The camera adds a
        // small, limited trim on top while it sees a hive tag; without one the trim fades to 0
        // and the aim is the odometry aim alone.
        if (turret != null) {
            turret.setVisionTrimDegrees(limelight.turretTrimDegrees(
                    odometryPose, turret.getTargetX(), turret.getTargetY()));
            turret.update(odometryPose);
            updateAimedRumble();
        }

        // ---- Panels Field drawing (robot, aim lines, spots; see FieldDrawing) ----
        Pose fieldPose = follower.pose();
        FieldDrawing.draw(fieldPose,
                aligning ? chassisAligner.isAimingAtTopSide()
                        : fieldPose.y() >= RobotConstants.Turret.SIDE_SWITCH_Y_INCHES,
                aligning && alignUsesHold ? alignHoldHeadingRad : Double.NaN,
                turret);

        // ---- Telemetry ----
        writeTelemetry();
    }

    /**
     * Stops the intake and zeros drive. Safe if init() failed partway.
     */
    @Override
    public void stop() {
        Scheduler.reset();
        activeShoot = null;
        if (intake != null) {
            intake.stop();
            intake.update();
        }
        if (outtake != null) {
            outtake.stop();
            outtake.update();
        }
        if (turret != null) {
            turret.stop();
        }
        if (limelight != null) {
            limelight.stop();
        }
        if (follower != null) {
            follower.manual(0.0, 0.0, 0.0);
            follower.update();
        }
    }

    /**
     * Gamepad 1 Share with a Limelight on the robot: sets the follower's X and Y to where the
     * camera sees the robot from the hive AprilTags. The heading is kept, because the Pinpoint
     * measures it better than the camera can. With no tag in view the pose is left alone and
     * the Driver Station says so. Gamepad 1 buzzes twice when the pose was changed.
     */
    private void relocalizeFromLimelight() {
        Pose before = follower.pose();
        Pose seen = limelight.relocalizedPose(before);
        if (seen == null) {
            limelight.setRelocalizeNote("NO TAG in view: the pose was NOT changed");
            return;
        }
        // Cancel automation first so it cannot drive on along a path made for the old pose.
        stopAlign();
        drivingToPose = false;
        flowerLowerPending = false;
        // A hold for the shot was for the old pose: it is taken again at the new one.
        shotHolding = false;
        follower.setPose(seen);
        follower.manual(0.0, 0.0, 0.0);
        limelight.onPoseReset(String.format(java.util.Locale.US,
                "done: X %+.1f in, Y %+.1f in (now %.1f, %.1f)",
                seen.x() - before.x(), seen.y() - before.y(), seen.x(), seen.y()));
        // The real controller, not driverPad: in SoloTeleOp that one is made up and cannot vibrate.
        gamepad1.rumbleBlips(2);
    }

    /** For subclasses: lines shown at the very top of the driving screen. Main TeleOp has none. */
    protected void addTopTelemetry() {
    }

    /**
     * For subclasses: a fixed flywheel RPM and Kp to use instead of the table, the shot spots
     * and the calculator. Read every loop. Main TeleOp has none.
     *
     * @return {RPM, Kp}, or {@code null} to use the normal choice
     */
    protected double[] flywheelOverride() {
        return null;
    }

    /**
     * For subclasses: drives to a pose along a Pedro line path, the way the drive buttons
     * do. Any stick cancels it. Does nothing before the follower exists.
     */
    protected void driveToPose(Pose target) {
        if (follower == null) {
            return;
        }
        stopAlign();
        flowerLowerPending = false;
        shotSpot = null;
        startDriveToPose(target);
    }

    /** For subclasses: true while a drive started with {@link #driveToPose(Pose)} is running. */
    protected boolean isDrivingToPose() {
        return drivingToPose;
    }

    /**
     * Starts a straight line from the robot's current pose to the given target.
     *
     * <p>If the robot is already there, a zero-length line path cannot be
     * constructed, so it simply holds that pose instead.
     */
    private void startDriveToPose(Pose target) {
        Pose current = follower.pose();

        if (current.distance(target) < 0.5) {
            follower.hold(target);
            drivingToPose = false;
            return;
        }

        Path targetPath = line(current, target).linear(current, target);
        follower.follow(targetPath);
        drivingToPose = true;
    }

    /**
     * The spot the robot is near, out of the spots that have an RPM or a turret direction of
     * their own: the nearest one within {@link RobotConstants.ShotSpots#RELEASE_DISTANCE_INCHES}.
     * Once near a spot, that spot is kept until the robot is {@link #NEAR_SPOT_KEEP_INCHES}
     * farther away than that.
     *
     * @return the spot, or {@code null} when none is near or
     *         {@link RobotConstants.ShotSpots#USE_WHEN_NEAR} is off
     */
    private ShotSpot findNearSpot(Pose pose) {
        if (!RobotConstants.ShotSpots.USE_WHEN_NEAR) {
            return null;
        }
        double radius = RobotConstants.ShotSpots.RELEASE_DISTANCE_INCHES;
        if (nearSpot != null && (nearSpot.hasRpm() || nearSpot.hasTurret())
                && pose.distance(nearSpot.pose) <= radius + NEAR_SPOT_KEEP_INCHES) {
            return nearSpot;
        }
        ShotSpot nearest = null;
        double nearestDistance = radius;
        for (ShotSpot spot : ShotSpot.values()) {
            if (!spot.hasRpm() && !spot.hasTurret()) {
                continue;
            }
            double distance = pose.distance(spot.pose);
            if (distance <= nearestDistance) {
                nearest = spot;
                nearestDistance = distance;
            }
        }
        return nearest;
    }

    /**
     * The spot whose RPM and Kp the flywheels use: the spot picked with a drive-to-pose
     * button if it has an RPM, otherwise the spot the robot is near if that has one.
     *
     * @return the spot, or {@code null} when the table sets the RPM
     */
    private ShotSpot flywheelSpot() {
        if (ShooterRPMTable.TUNING_MODE) {
            return null;
        }
        if (shotSpot != null && shotSpot.hasRpm()) {
            return shotSpot;
        }
        return nearSpot != null && nearSpot.hasRpm() ? nearSpot : null;
    }

    /**
     * The spot whose turret correction the turret uses: the spot the robot is near, if it
     * has a turret direction and lies on the half of the field the turret is aiming at.
     *
     * @return the spot, or {@code null} when {@link TurretAngleTable} sets the correction
     */
    private ShotSpot turretSpot() {
        return turret != null && nearSpot != null && nearSpot.hasTurret()
                && nearSpot.isTop() == turret.isAimingAtTopSide() ? nearSpot : null;
    }

    /** True when the flywheel RPM comes from {@link ShooterCalculator} rather than the table. */
    private boolean usingShooterCalculator() {
        return RobotConstants.Outtake.USE_SHOOTER_CALCULATOR && !ShooterRPMTable.TUNING_MODE;
    }

    /**
     * Flywheel RPM from {@link ShooterCalculator} for the hive the robot is shooting at,
     * kept inside the table's MIN_RPM to MAX_RPM. Where the calculator has no valid shot
     * (too close to the hive, or bad constants) the table RPM is used, so the flywheels
     * never drop to zero mid-match.
     */
    private double calculatorRpmFor(Pose pose) {
        // Same side as the turret: the bottom hive (Y below the switch line) is Red.
        boolean top = turret != null
                ? turret.isAimingAtTopSide()
                : pose.y() >= RobotConstants.Turret.SIDE_SWITCH_Y_INCHES;
        calculatorTargetIsRed = !top;
        calculatorDistanceInches =
                ShooterCalculator.getDistanceToHive(pose.x(), pose.y(), calculatorTargetIsRed);
        calculatorRpm = ShooterCalculator.calculateRPM(pose.x(), pose.y(), calculatorTargetIsRed,
                RobotConstants.Outtake.FLYWHEEL_DIAMETER_INCHES,
                RobotConstants.Outtake.SHOT_EFFICIENCY);
        calculatorFellBack = !(calculatorRpm > 0.0) || Double.isInfinite(calculatorRpm);
        if (calculatorFellBack) {
            return ShooterRPMTable.rpmFor(pose);
        }
        return Math.max(ShooterRPMTable.MIN_RPM, Math.min(ShooterRPMTable.MAX_RPM, calculatorRpm));
    }

    /**
     * The flower spot (see {@link RobotConstants.FlowerSpots}) nearest the given pose. Spots
     * whose X, Y or heading is NaN are not set yet and are skipped.
     *
     * @return the pose to drive to, or {@code null} when no spot is set
     */
    private Pose nearestFlowerPose(Pose from) {
        double[][] spots = {
                {RobotConstants.FlowerSpots.LEFT_X, RobotConstants.FlowerSpots.LEFT_Y,
                        RobotConstants.FlowerSpots.LEFT_HEADING},
                {RobotConstants.FlowerSpots.TOP_X, RobotConstants.FlowerSpots.TOP_Y,
                        RobotConstants.FlowerSpots.TOP_HEADING},
                {RobotConstants.FlowerSpots.RIGHT_X, RobotConstants.FlowerSpots.RIGHT_Y,
                        RobotConstants.FlowerSpots.RIGHT_HEADING},
                {RobotConstants.FlowerSpots.BOTTOM_X, RobotConstants.FlowerSpots.BOTTOM_Y,
                        RobotConstants.FlowerSpots.BOTTOM_HEADING},
        };
        Pose nearest = null;
        double nearestDistance = Double.MAX_VALUE;
        for (double[] s : spots) {
            if (Double.isNaN(s[0]) || Double.isNaN(s[1]) || Double.isNaN(s[2])) {
                continue;
            }
            Pose candidate = new Pose(s[0], s[1], Math.toRadians(s[2]));
            double distance = from.distance(candidate);
            if (distance < nearestDistance) {
                nearest = candidate;
                nearestDistance = distance;
            }
        }
        return nearest;
    }

    /**
     * The shooting spot nearest the given pose, out of every {@link ShotSpot}: A to F, TOP_A to
     * TOP_E and the four drive-to spots. Unused spares (G and H at 0, 0) are skipped, and join
     * in by themselves once they get an X and Y in {@link ShooterSettings}.
     */
    private static ShotSpot nearestShotSpot(Pose from) {
        // The drive-to spots always have a place, so there is always a nearest one.
        ShotSpot nearest = ShotSpot.BOTTOM_SHOOT;
        for (ShotSpot spot : ShotSpot.values()) {
            if (spot.hasPlace() && from.distance(spot.pose) < from.distance(nearest.pose)) {
                nearest = spot;
            }
        }
        return nearest;
    }

    /** Drives to a shot spot and switches the flywheels to its RPM and Kp. */
    private void startDriveToShot(ShotSpot spot) {
        flowerLowerPending = false;
        shotSpot = spot;
        startDriveToPose(spot.pose);
    }

    /**
     * Gamepad 1 Triangle: starts turning the chassis toward the hive side on the robot's half of
     * the field. Ends any drive-to-pose. With
     * {@link RobotConstants.ChassisAlign#HOLD_TURRET_STRAIGHT} the turret is also held
     * straight ahead until {@link #stopAlign()}.
     */
    private void startAlign(boolean useFollowerHold) {
        aligning = true;
        alignUsesHold = useFollowerHold;
        drivingToPose = false;
        flowerLowerPending = false;
        boolean top = follower.pose().y() >= RobotConstants.Turret.SIDE_SWITCH_Y_INCHES;
        if (turret != null) {
            if (RobotConstants.ChassisAlign.HOLD_TURRET_STRAIGHT) {
                turretModeBeforeAlign = turret.getMode();
                turretHeldByAlign = true;
                // A jog released just now must not switch the turret back to MANUAL.
                turretJogging = false;
                turret.setHomeAngle(0.0);
                turret.setMode(TurretSubsystem.TurretMode.HOME);
            } else if (turret.getMode() == TurretSubsystem.TurretMode.TRACKING) {
                // Both are aiming, so pick the same side, also near the switch line.
                top = turret.isAimingAtTopSide();
            }
        }
        chassisAligner.start(top);

        if (useFollowerHold) {
            // Hold this spot and turn to the aim heading (calculated + trim + table
            // corrections) with Pedro's own controllers. Sticks do not drive until Triangle
            // is released.
            Pose here = follower.pose();
            alignHoldHeadingRad = ChassisAlignTable.aimHeading(here, top);
            follower.hold(new Pose(here.x(), here.y(), alignHoldHeadingRad));
        }
    }

    /**
     * Gives turning back to the driver, and returns the turret to what it was doing unless
     * the operator has taken it over since. Does nothing if not aligning.
     */
    private void stopAlign() {
        if (!aligning) {
            return;
        }
        aligning = false;
        alignUsesHold = false;
        if (turretHeldByAlign) {
            turretHeldByAlign = false;
            turret.setHomeAngle(Math.toRadians(RobotConstants.Turret.HOME_ANGLE_DEGREES));
            turret.setMode(turretModeBeforeAlign);
        }
    }

    /**
     * Holds the robot where it is while a shot runs and the drive sticks are centred, so a
     * push does not spoil the shot (see {@link RobotConstants.Drive#HOLD_WHILE_SHOOTING}).
     * Pedro's follower holds the place and the heading the robot had when the hold began.
     *
     * <p>The hold begins only once the robot has all but stopped, so a robot that is still
     * rolling is not pulled back. It ends when the shot ends or a stick is moved: the next
     * stick command takes the follower back, as after a chassis align. It never takes over
     * from a drive to a spot or from chassis align. Call every loop, before the drive command.
     *
     * @param sticksMoved whether any drive stick is outside the cancel deadzone
     */
    private void updateShotHold(boolean sticksMoved) {
        boolean wanted = RobotConstants.Drive.HOLD_WHILE_SHOOTING
                && shotButtonHeld() && !sticksMoved && !drivingToPose && !aligning;
        if (!wanted) {
            shotHolding = false;
            return;
        }
        if (shotHolding) {
            return;
        }
        double speed = follower.velocity().linSpeed();
        double turnDegPerSec = Math.toDegrees(follower.velocity().omega);
        if (speed <= RobotConstants.Drive.SHOT_HOLD_MAX_SPEED_IN_PER_S
                && Math.abs(turnDegPerSec) <= RobotConstants.Drive.SHOT_HOLD_MAX_TURN_DEG_PER_S) {
            follower.hold(follower.pose());
            shotHolding = true;
        }
    }

    /** @return true while a shot is asked for: Gamepad 2 R1, or the gate held open with L2 */
    private boolean shotButtonHeld() {
        return operatorPad.right_bumper
                || operatorPad.left_trigger > RobotConstants.Intake.TRIGGER_DEADZONE;
    }

    /**
     * @return {@code true} if any stick is outside the cancel deadzone
     */
    private boolean driverIsMoving(double forward, double strafe, double turn) {
        double deadzone = RobotConstants.Drive.AUTOMATION_CANCEL_DEADZONE;
        return Math.abs(forward) > deadzone
                || Math.abs(strafe) > deadzone
                || Math.abs(turn) > deadzone;
    }

    /**
     * Sends stick values to Pedro using robot-centric or field-centric math.
     *
     * @param forward forward power in [-1, 1], robot-centric before conversion
     * @param strafe  lateral power in [-1, 1], left positive (+Y in Pedro)
     * @param turn    heading power in [-1, 1], counterclockwise positive
     */
    private void commandManualDrive(double forward, double strafe, double turn) {
        if (fieldCentric) {
            DrivePowers powers = ManualDrive.fieldCentric(
                    forward,
                    strafe,
                    turn,
                    follower.pose().heading(),
                    -fieldCentricOffsetRad
            );
            follower.manual(powers);
        } else {
            follower.manual(forward, strafe, turn);
        }
    }

    /**
     * Gamepad 2 face buttons: Cross hold = intake, Triangle hold = reverse intake,
     * Square hold = transfer, Circle hold = reverse transfer.
     *
     * <p>While the intake is locked because it is full ({@link #intakeIsLocked()}), Cross
     * does nothing. Reverse still works and unlocks the intake, since it pushes balls out.
     */
    private void updateIntakeFromGamepad() {
        if (operatorPad.triangle) {
            intake.reverse();
            intakeLocked = false;
        } else if (operatorPad.cross && !intakeIsLocked()) {
            intake.intake();
        } else {
            intake.stopIntake();
        }

        if (operatorPad.square) {
            intake.transfer();
        } else if (operatorPad.circle) {
            intake.reverseTransfer();
        } else {
            intake.stopTransfer();
        }
    }

    /**
     * TeleOp shoot (Gamepad 2 R1): fires at once, with no waits. On the press the gate opens
     * and the intake and transfer feed the balls into the flywheels (which run all TeleOp),
     * and the turret is held still. It keeps feeding until R1 is released; the release
     * stops the feed, closes the gate and lets the turret aim again (see the R1 code in
     * {@code loop()}).
     *
     * <p>It does NOT wait for the flywheels to be at speed or for the turret to be aimed:
     * a ball fired before that misses. ({@link #turretReadyToShoot()} is kept, unused.)
     */
    private Command shootBalls() {
        return sequential(
                instant(() -> {
                    setTurretShotFreeze(true);
                    outtake.setGateOpen(true);
                }),
                waitMs(RobotConstants.Auto.GATE_OPEN_WAIT_MS),
                instant(() -> {
                    intake.intake();
                    intake.transfer();
                }),
                // Keep feeding until the release of R1 cancels this command.
                waitUntil(() -> false)
        );
    }

    /**
     * Vibrates Gamepad 1 and Gamepad 2 once when the intake becomes full (4 balls on board),
     * which {@link IntakeFullDetector} tells from the intake motor current, and locks the
     * intake button from then on (see {@link #intakeIsLocked()}). It vibrates again only
     * after the intake has stopped being full: the intake was let go, the balls were shot,
     * or the current dropped.
     *
     * <p>The current is only watched while the intake is pulling balls in against the closed
     * gate. With the gate open or a shot running the balls are leaving, so a high current
     * there does not mean full. Call every loop after {@code intake.update()} and
     * {@code outtake.update()}.
     */
    private void updateIntakeFullBuzz() {
        boolean pullingIn = RobotConstants.Intake.FULL_BUZZ_ENABLED
                && intake.getState() == IntakeSubsystem.IntakeState.INTAKING
                && !outtake.isGateOpen()
                && !isShootActive();
        // Asking the hub for the current takes a few milliseconds, so only ask on the loops
        // that use it.
        double amps = pullingIn ? intake.getIntakeCurrentAmpsCompensated() : 0.0;
        if (intakeFull.update(pullingIn, amps)) {
            // The real controllers, not driverPad / operatorPad: in SoloTeleOp those two
            // are made up and cannot vibrate.
            gamepad1.rumble(1.0, 1.0, INTAKE_FULL_RUMBLE_MS);
            gamepad2.rumble(1.0, 1.0, INTAKE_FULL_RUMBLE_MS);
            intakeFullBuzzCount++;
            // From the next loop on the intake button does nothing, until the balls leave.
            intakeLocked = true;
        }
    }

    /**
     * @return true while the intake button must not run the intake: the intake became full
     *         (4 balls) and no shot, hand-opened gate or intake reverse has come since.
     *         Always false with {@link RobotConstants.Intake#FULL_LOCK_ENABLED} or
     *         {@link RobotConstants.Intake#FULL_BUZZ_ENABLED} off, so switching either off
     *         in Panels frees a locked intake right away.
     */
    private boolean intakeIsLocked() {
        return intakeLocked
                && RobotConstants.Intake.FULL_LOCK_ENABLED
                && RobotConstants.Intake.FULL_BUZZ_ENABLED;
    }

    /**
     * Driver Station lines for the intake-full buzz. They show the numbers needed to set
     * {@link RobotConstants.Intake#FULL_CURRENT_AMPS} and
     * {@link RobotConstants.Intake#FULL_HOLD_MS}.
     */
    private void addIntakeFullTelemetry() {
        if (!RobotConstants.Intake.FULL_BUZZ_ENABLED) {
            telemetry.addData("Intake full buzz", "OFF (Intake.FULL_BUZZ_ENABLED is false)");
            return;
        }
        if (intakeFull.isWatching()) {
            telemetry.addData("Intake current", "%.2f A now, %.2f A highest this run"
                            + " (scaled to %.1f V, battery %.1f V)",
                    intakeFull.getAmps(), intakeFull.getHighestAmps(),
                    RobotConstants.Intake.FULL_REFERENCE_VOLTS, intake.getLastBatteryVolts());
        } else {
            // Only read while the intake pulls in against the closed gate.
            telemetry.addData("Intake current", "not read now, %.2f A highest last run",
                    intakeFull.getHighestAmps());
        }
        telemetry.addData("Intake full", "%s | needs %.2f A or more for %.0f ms, longest so far %.0f ms"
                        + " | buzzes %d",
                intakeFull.isFull() ? "YES" : "no",
                RobotConstants.Intake.FULL_CURRENT_AMPS, RobotConstants.Intake.FULL_HOLD_MS,
                intakeFull.getLongestHighMs(), intakeFullBuzzCount);
        if (!RobotConstants.Intake.FULL_LOCK_ENABLED) {
            telemetry.addData("Intake lock", "OFF (Intake.FULL_LOCK_ENABLED is false)");
        } else if (intakeLocked) {
            telemetry.addData("Intake lock", "LOCKED, 4 balls: intake button does nothing."
                    + " Shoot, open the gate or reverse the intake to unlock");
        } else {
            telemetry.addData("Intake lock", "open");
        }
    }

    /** Holds the turret still during a shot (see {@link TurretSubsystem#setShotFreeze}). */
    private void setTurretShotFreeze(boolean freeze) {
        if (turret != null) {
            turret.setShotFreeze(freeze);
        }
    }

    /**
     * @return {@code true} if the shot does not need to wait for the turret:
     *         there is no turret, the turret is aimed at its target, the
     *         operator has deliberately parked it (HOME / MANUAL / DISABLED) and
     *         is aiming with the whole robot instead, or a fault has stopped it
     *         (it will not get any closer by waiting)
     */
    private boolean turretReadyToShoot() {
        return turret == null
                || turret.getMode() != TurretSubsystem.TurretMode.TRACKING
                || turret.hasEncoderFault()
                || turret.isAimedAtTarget();
    }

    /**
     * Vibrates Gamepad 1 and Gamepad 2 once each time the turret becomes aimed at the hive (TRACKING and
     * on target, see {@link TurretSubsystem#isAimedAtTarget()}). It vibrates again only
     * after the turret has been off target for {@link #AIMED_RUMBLE_REARM_MS}. Call every
     * loop after {@code turret.update()}. Does not block.
     */
    private void updateAimedRumble() {
        if (turret.isAimedAtTarget()) {
            if (!aimedRumbleDone) {
                // The real controllers, not driverPad / operatorPad: in SoloTeleOp those
                // two are made up and cannot vibrate.
                gamepad1.rumble(AIMED_RUMBLE_MS);
                gamepad2.rumble(AIMED_RUMBLE_MS);
                aimedRumbleDone = true;
            }
            notAimedTimer.reset();
        } else if (notAimedTimer.milliseconds() >= AIMED_RUMBLE_REARM_MS) {
            aimedRumbleDone = false;
        }
    }

    /**
     * @return {@code true} if the shoot-balls Ivy command is still scheduled
     *         or running
     */
    private boolean isShootActive() {
        return activeShoot != null
                && (Scheduler.isScheduled(activeShoot) || Scheduler.isRunning(activeShoot));
    }

    /**
     * Gamepad 2 turret controls. The hive is the only field target.
     *
     * <ul>
     *   <li>Dpad Left (hold): move the turret LEFT (counterclockwise from above) at
     *       {@link RobotConstants.Turret#JOG_POWER}. It stops where it is when the button
     *       is released and stays in MANUAL until Dpad Up or Down is pressed.</li>
     *   <li>Dpad Right (hold): the same, to the RIGHT.</li>
     *   <li>Dpad Up: face STRAIGHT AHEAD on the robot and hold that
     *       ({@link RobotConstants.Turret#HOME_ANGLE_DEGREES}). Pressing it again changes
     *       nothing.</li>
     *   <li>Dpad Down: TRACK the hive. The aim comes from the turret encoder angle and
     *       the hive position on the field, and the robot's field Y picks the top or
     *       bottom hive side.</li>
     * </ul>
     *
     * <p>Dpad Up and Down also clear a turret fault stop and try again. While a jog button
     * is held it wins over Up / Down; press Up or Down after letting go.
     *
     * <p>The turret is in TRACKING from Play on (set in {@link #init()}).
     */
    private void updateTurretFromGamepad() {
        // Read both edges every loop, even while jogging, so a button held through a jog
        // does not fire later by itself.
        boolean forwardPressed = turretForwardToggle.update(operatorPad.dpad_up);
        boolean hivePressed = turretHiveToggle.update(operatorPad.dpad_down);

        // The turret buttons win over chassis align: from now on it must not hand the
        // turret back to its old mode.
        if (operatorPad.dpad_up || operatorPad.dpad_down
                || operatorPad.dpad_left || operatorPad.dpad_right) {
            turretHeldByAlign = false;
        }

        // Manual move: held buttons, not edges. Left = +power (counterclockwise).
        boolean jogLeft = operatorPad.dpad_left;
        boolean jogRight = operatorPad.dpad_right;
        if (jogLeft != jogRight) {
            turret.jog(jogLeft ? RobotConstants.Turret.JOG_POWER : -RobotConstants.Turret.JOG_POWER);
            turretJogging = true;
            return;
        }
        if (turretJogging) {
            // Both released (or both held): stop where it is. Stays in MANUAL.
            turret.jog(0.0);
            turretJogging = false;
        }

        if (hivePressed) {
            turret.clearFault();
            turret.setAutoSelectSide(true);
            turret.setMode(TurretSubsystem.TurretMode.TRACKING);
        } else if (forwardPressed) {
            turret.clearFault();
            turret.setHomeAngle(Math.toRadians(RobotConstants.Turret.HOME_ANGLE_DEGREES));
            turret.setMode(TurretSubsystem.TurretMode.HOME);
        }
    }

    /**
     * One telemetry.update() per loop, as required by the Driver Station.
     */
    private void writeTelemetry() {
        long now = System.nanoTime();
        double loopMs = (now - lastLoopNanos) / 1_000_000.0;
        lastLoopNanos = now;

        Pose pose = follower.pose();
        addTopTelemetry();
        addDriverScreen(pose);
        if (showTuningLines()) {
            addTuningTelemetry(pose, loopMs);
        } else {
            telemetry.addLine("Tuning lines are hidden (Panels: DriverScreen.SHOW_TUNING_LINES)");
        }
        telemetry.update();
    }

    /**
     * @return true when the tuning lines are shown below the driver screen: the Panels switch
     *         {@link RobotConstants.DriverScreen#SHOW_TUNING_LINES} is on, or a tuning mode
     *         that needs them is. A tuning OpMode returns true.
     */
    protected boolean showTuningLines() {
        return RobotConstants.DriverScreen.SHOW_TUNING_LINES
                || ShooterRPMTable.TUNING_MODE
                || TurretAngleTable.isTuning();
    }

    /**
     * For subclasses: the text shown on the WARNINGS line when a controller this OpMode needs
     * is not connected.
     *
     * @return the warning, or {@code null} when every controller is connected
     */
    protected String gamepadWarning() {
        if (gamepad1.getGamepadId() == Gamepad.ID_UNASSOCIATED) {
            return "GAMEPAD 1 NOT CONNECTED (Options+Cross)";
        }
        if (gamepad2.getGamepadId() == Gamepad.ID_UNASSOCIATED) {
            return "GAMEPAD 2 NOT CONNECTED (Options+Circle)";
        }
        return null;
    }

    /**
     * The short driver screen: the five lines a driver needs in a match, always in the same
     * order at the top of the Driver Station. Everything else is a tuning line (see
     * {@link #showTuningLines()}).
     */
    private void addDriverScreen(Pose pose) {
        telemetry.addData("SHOT", shotText(pose));
        telemetry.addData("INTAKE", intakeText());
        telemetry.addData("TIME LEFT", timeLeftText());
        telemetry.addData("DRIVE", driveText());
        telemetry.addData("WARNINGS", warningsText());
    }

    /**
     * SHOT line: READY when a ball fired now would leave with the flywheels at speed and the
     * aim on the hive, otherwise what it is still waiting for. It only reports: R1 still
     * shoots at once, ready or not.
     */
    private String shotText(Pose pose) {
        StringBuilder waitingFor = new StringBuilder();
        if (!outtake.atSpeed()) {
            waitingFor.append(String.format(Locale.US, "flywheels %.0f / %.0f of %.0f RPM",
                    outtake.getLeftRpm(), outtake.getRightRpm(), outtake.getTargetRpm()));
        }
        if (aligning) {
            double errorDeg = alignUsesHold
                    ? Math.toDegrees(AngleUnit.normalizeRadians(alignHoldHeadingRad - pose.heading()))
                    : chassisAligner.getErrorDegrees();
            boolean aligned = alignUsesHold
                    ? Math.abs(errorDeg) <= RobotConstants.ChassisAlign.TOLERANCE_DEGREES
                    : chassisAligner.isAligned();
            if (!aligned) {
                addReason(waitingFor, String.format(Locale.US,
                        "chassis %.1f deg off the hive", errorDeg));
            }
        }
        String note = "";
        if (turret != null) {
            if (turret.hasEncoderFault()) {
                addReason(waitingFor, "turret STOPPED");
            } else if (turret.getMode() == TurretSubsystem.TurretMode.TRACKING) {
                if (!turret.isAimedAtTarget()) {
                    // On its angle but not aimed: the hive is past a turret soft limit.
                    addReason(waitingFor, turret.isOnTarget()
                            ? "turret at its limit (turn the robot)" : "turret aiming");
                }
            } else if (!aligning) {
                // The operator has parked the turret: the screen cannot tell where it points.
                note = " (turret " + turret.getMode() + ", NOT tracking the hive)";
            }
        }
        boolean shooting = isShootActive() || outtake.isGateOpen();
        if (waitingFor.length() == 0) {
            return (shooting ? "SHOOTING" : "READY") + note;
        }
        return (shooting ? "SHOOTING, but " : "NOT READY: ") + waitingFor + note;
    }

    /** Adds one more thing to a comma-separated list. */
    private static void addReason(StringBuilder list, String reason) {
        if (list.length() > 0) {
            list.append(", ");
        }
        list.append(reason);
    }

    /**
     * INTAKE line: whether the robot is full (from {@link IntakeFullDetector}) and what the
     * intake is doing. The robot does not count single balls, so it is "full" or "not full".
     */
    private String intakeText() {
        String doing = intake.getState() == IntakeSubsystem.IntakeState.INTAKING ? "running"
                : intake.getState() == IntakeSubsystem.IntakeState.REVERSING ? "REVERSING" : "off";
        if (!RobotConstants.Intake.FULL_BUZZ_ENABLED) {
            return doing + " (full check is OFF)";
        }
        if (intakeIsLocked()) {
            return "FULL, intake button locked: shoot, open the gate or reverse to unlock";
        }
        return intakeFull.isFull() ? "FULL, " + doing : "not full, " + doing;
    }

    /**
     * TIME LEFT line: counts down {@link RobotConstants.DriverScreen#MATCH_SECONDS} from Play.
     * It is the robot's own count from the Play button, not the field's timer.
     */
    private String timeLeftText() {
        double sincePlay = matchTimer.seconds();
        double matchSeconds = RobotConstants.DriverScreen.MATCH_SECONDS;
        if (!(matchSeconds > 0.0)) {
            return minutesAndSeconds(sincePlay) + " since Play";
        }
        double left = matchSeconds - sincePlay;
        return left > 0.0 ? minutesAndSeconds(left) : "0:00 (time is up)";
    }

    /** @return seconds as m:ss, rounded up so it reaches 0:00 only when the time is over */
    private static String minutesAndSeconds(double seconds) {
        int whole = (int) Math.ceil(Math.max(0.0, seconds));
        return String.format(Locale.US, "%d:%02d", whole / 60, whole % 60);
    }

    /** DRIVE line: who is driving the robot right now, the sticks or an automatic move. */
    private String driveText() {
        if (drivingToPose) {
            return "DRIVING TO " + (flowerLowerPending ? "the flower"
                    : shotSpot != null ? "spot " + shotSpot : "a spot") + " (any stick cancels)";
        }
        if (aligning) {
            return "ALIGNING the chassis to the hive";
        }
        if (shotHolding) {
            return "HOLDING its place for the shot (any stick drives)";
        }
        return String.format(Locale.US, "sticks, %.0f%% speed%s",
                speedMultiplier * 100.0, fieldCentric ? ", field-centric" : "");
    }

    /** WARNINGS line: everything that is wrong right now, or "none". */
    private String warningsText() {
        StringBuilder warnings = new StringBuilder();
        String pads = gamepadWarning();
        if (pads != null) {
            addReason(warnings, pads);
        }
        if (turret != null && turret.hasEncoderFault()) {
            addReason(warnings, "TURRET STOPPED (G2 Dpad Down tries again)");
        }
        if (!outtake.getControllerFault().isEmpty()) {
            addReason(warnings, "FLYWHEELS: " + outtake.getControllerFault());
        }
        if (flywheelOverride() == null && usingShooterCalculator() && calculatorFellBack) {
            addReason(warnings, "no calculated shot from here (table RPM is used)");
        }
        return warnings.length() > 0 ? warnings.toString() : "none";
    }

    /**
     * Every tuning line: turret, Limelight, chassis align, pose, intake current, flywheels
     * and loop time. Shown below the driver screen when {@link #showTuningLines()} says so.
     */
    private void addTuningTelemetry(Pose pose, double loopMs) {
        // Turret first: its state, warnings and angles must be visible without
        // scrolling the Driver Station, because they show why it is or is not aiming.
        if (turret != null) {
            addTurretButtonNote();
            turret.addTelemetry(telemetry);
            telemetry.addData("Turret target (in)", "(%.1f, %.1f), %.1f in away",
                    turret.getTargetX(), turret.getTargetY(), turret.getDistanceToTarget(pose));
            TurretAngleTable.addTelemetry(telemetry, pose, turret.isAimingAtTopSide());
            ShotSpot turretSpot = turretSpot();
            if (turretSpot != null && !TurretAngleTable.isTuning()) {
                telemetry.addData("Turret shot spot", "%s: %+.1f correction (replaces the table's)",
                        turretSpot, turretSpot.turretCorrectionDegrees());
            }
        } else {
            telemetry.addData("Turret", "DISABLED (TURRET_ENABLED = false)");
        }
        limelight.addTelemetry(telemetry, pose);
        if (aligning && alignUsesHold) {
            double errorDeg = Math.toDegrees(AngleUnit.normalizeRadians(
                    alignHoldHeadingRad - pose.heading()));
            telemetry.addData("Chassis align", "HOLD %s hive, error %.1f deg%s",
                    chassisAligner.isAimingAtTopSide() ? "TOP" : "BOTTOM", errorDeg,
                    Math.abs(errorDeg) <= RobotConstants.ChassisAlign.TOLERANCE_DEGREES
                            ? " (ALIGNED)" : "");
        } else if (aligning) {
            telemetry.addData("Chassis align", "%s hive, error %.1f deg%s",
                    chassisAligner.isAimingAtTopSide() ? "TOP" : "BOTTOM",
                    chassisAligner.getErrorDegrees(),
                    chassisAligner.isAligned() ? " (ALIGNED)" : "");
        } else {
            telemetry.addData("Chassis align", "OFF (" + alignButtonName() + ")");
        }
        // Shown even while align is off, so a spot's calculated heading can be read.
        ChassisAlignTable.addTelemetry(telemetry, pose, aligning
                ? chassisAligner.isAimingAtTopSide()
                : pose.y() >= RobotConstants.Turret.SIDE_SWITCH_Y_INCHES);
        telemetry.addData("X (in)", pose.x());
        telemetry.addData("Y (in)", pose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(pose.heading()));
        telemetry.addData("Start pose was", startPoseSource);
        telemetry.addData("Drive mode", fieldCentric ? "FIELD" : "ROBOT");
        telemetry.addData("Drive speed", "%.0f%%", speedMultiplier * 100.0);
        telemetry.addData("Intake", intake.getState());
        addIntakeFullTelemetry();
        telemetry.addData("Transfer", intake.getTransferState());
        double[] shooterOverride = flywheelOverride();
        if (shooterOverride != null) {
            telemetry.addData("Shooter", "%.0f RPM, Kp %.5f (fixed by the OpMode)",
                    shooterOverride[0], shooterOverride[1]);
        } else if (usingShooterCalculator()) {
            telemetry.addData("Hive distance (in)", "%.1f to %s hive (no shot inside %.1f)",
                    calculatorDistanceInches, calculatorTargetIsRed ? "RED" : "BLUE",
                    ShooterCalculator.MIN_SHOT_DISTANCE_IN);
            telemetry.addData("Shooter RPM", "%.0f (%s)", outtake.getTargetRpm(),
                    calculatorFellBack ? "TABLE, calculator has no shot here"
                            : calculatorRpm != outtake.getTargetRpm()
                            ? String.format(java.util.Locale.US,
                                    "calculator wants %.0f, limited", calculatorRpm)
                            : "from calculator");
            telemetry.addData("Shooter Kp", "L %.5f / R %.5f (fixed)",
                    outtake.getLeftKp(), outtake.getRightKp());
        } else if (flywheelSpot() != null) {
            telemetry.addData("Shooter spot", "%s: %.0f RPM, Kp L %.5f / R %.5f",
                    flywheelSpot(), outtake.getTargetRpm(), outtake.getLeftKp(), outtake.getRightKp());
        } else {
            // The same pose the flywheels were set from: the camera's while it sees a hive tag.
            telemetry.addData("Hive distance from", limelight.isUsedForRpm()
                    ? "LIMELIGHT (hive tag in view)" : "odometry");
            ShooterRPMTable.addTelemetry(telemetry, limelight.shooterPose(pose));
        }
        telemetry.addData("Outtake Motor", outtake.getMotorState());
        telemetry.addData("Outtake RPM (L/R)", "%.0f / %.0f (target=%.0f, atSpeed=%b)",
                outtake.getLeftRpm(), outtake.getRightRpm(), outtake.getTargetRpm(), outtake.atSpeed());
        telemetry.addData("Outtake Vbat / command (L/R)", "%.2f V / %.2f V, %.2f V",
                outtake.getBatteryVoltage(), outtake.getLeftVoltageCommand(),
                outtake.getRightVoltageCommand());
        if (!outtake.getControllerFault().isEmpty()) {
            telemetry.addData("Outtake controller fault", outtake.getControllerFault());
        }
        telemetry.addData("Outtake Gate", outtake.isGateOpen() ? "OPEN" : "CLOSED");
        telemetry.addData("Shoot balls", isShootActive() ? "RUNNING" : "OFF");
        telemetry.addData("Servo", servo == null
                ? "DISABLED"
                : (flowerIsDown ? "FLOWER_DOWN" : "FLOWER_UP"));
        addGamepadStatus();
        telemetry.addData("Drive to pose", drivingToPose ? "FOLLOWING" : "OFF");
        telemetry.addData("Loop (ms)", loopMs);
    }
}
