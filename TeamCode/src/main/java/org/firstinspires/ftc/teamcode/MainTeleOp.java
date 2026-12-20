package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.function.DoubleSupplier;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

/**
 * Match TeleOp: mecanum drive through Pedro's follower, plus intake, transfer
 * and the two-position servo.
 *
 * <p>Gamepad 1 drives; Gamepad 2 runs the intake and transfer. Bindings are
 * listed in {@link #init()} telemetry. Buttons use their PS5 DualSense names.
 * {@link SoloTeleOp} is this same OpMode with both jobs on one controller.
 *
 * <p>Hardware: four mecanum motors and Pinpoint from {@link Constants}, plus
 * the intake, transfer and two-position servo from {@link RobotConstants}.
 *
 * <p>Do not run path-following (home pose) until Pinpoint and Foresight are
 * tuned. Manual drive still works before that if motor directions are right.
 */
@TeleOp(name = RobotConstants.OpModeNames.MAIN_TELEOP, group = RobotConstants.OpModeGroups.TELEOP)
public class MainTeleOp extends OpMode {

    /**
     * Set to {@code true} to bring back the {@code flower} servo on Gamepad 1
     * (Cross = positions A/B, hold R2 = twitch). While {@code false} the servo is never touched (no
     * hardware lookup, no position command), so TeleOp runs fine without it
     * configured.
     */
    private static final boolean FLOWER_SERVO_ENABLED = true;

    /**
     * Set to {@code false} to run TeleOp without the Red HIVE turret. While {@code false}
     * the two turret servos and the turret encoder are never touched (no hardware lookup,
     * no power), so TeleOp runs fine without them configured.
     */
    private static final boolean TURRET_ENABLED = true;

    /**
     * Set to {@code false} to run TeleOp without the shooter flywheels. While {@code false}
     * the two outtake motors and the gate servo are never touched (no hardware lookup, no
     * power), so TeleOp runs fine without them configured.
     */
    private static final boolean SHOOTER_ENABLED = true;

    /**
     * A drive-to-pose spot with its own flywheel RPM and Kp, set in
     * {@link RobotConstants.ShotSpots}. The values are read every loop so Panels edits
     * apply right away.
     */
    private enum ShotSpot {
        BOTTOM_ANGLE_SHOOT(RobotConstants.Field.BOTTOM_ANGLE_SHOOT,
                () -> RobotConstants.ShotSpots.BOTTOM_ANGLE_SHOOT_RPM,
                () -> RobotConstants.ShotSpots.BOTTOM_ANGLE_SHOOT_KP),
        TOP_ANGLE_SHOOT(RobotConstants.Field.TOP_ANGLE_SHOOT,
                () -> RobotConstants.ShotSpots.TOP_ANGLE_SHOOT_RPM,
                () -> RobotConstants.ShotSpots.TOP_ANGLE_SHOOT_KP),
        BOTTOM_SHOOT(RobotConstants.Field.BOTTOM_SHOOT,
                () -> RobotConstants.ShotSpots.BOTTOM_SHOOT_RPM,
                () -> RobotConstants.ShotSpots.BOTTOM_SHOOT_KP),
        OPPOSE_POSE(RobotConstants.Field.OPPOSE_POSE,
                () -> RobotConstants.ShotSpots.OPPOSE_POSE_RPM,
                () -> RobotConstants.ShotSpots.OPPOSE_POSE_KP);

        final Pose pose;
        final DoubleSupplier rpm;
        final DoubleSupplier kp;

        ShotSpot(Pose pose, DoubleSupplier rpm, DoubleSupplier kp) {
            this.pose = pose;
            this.rpm = rpm;
            this.kp = kp;
        }
    }

    private Follower follower;
    private IntakeSubsystem intake;
    private TurretSubsystem turret;
    private OuttakeSubsystem outtake;

    /**
     * Spot whose RPM and Kp the flywheels use while the calculator is switched off, or
     * {@code null} to use the table. Ignored while the calculator is in use.
     */
    private ShotSpot shotSpot;
    private Command activeShoot;
    /** Last {@link ShooterCalculator} result, for telemetry. */
    private double calculatorDistanceInches;
    private double calculatorRpm;
    private boolean calculatorTargetIsRed;
    /** True when the calculator had no valid shot and the table RPM was used instead. */
    private boolean calculatorFellBack;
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
    private final ToggleButton topAngleShootToggle = new ToggleButton();
    private final ToggleButton bottomAngleShootToggle = new ToggleButton();
    private final ToggleButton speedUpToggle = new ToggleButton();
    private final ToggleButton speedDownToggle = new ToggleButton();
    private final ToggleButton backToggle = new ToggleButton();
    private final ToggleButton servoToggle = new ToggleButton();
    private final ToggleButton alignToggle = new ToggleButton();
    /** Gamepad 2 Dpad Up: makes the turret's current position its zero (straight ahead). */
    private final ToggleButton turretZeroToggle = new ToggleButton();
    /** Turns the chassis toward the hive while {@link #aligning} (Gamepad 1 Triangle). */
    private final ChassisAligner chassisAligner = new ChassisAligner();
    private boolean aligning;
    private boolean fieldCentric;
    private double fieldCentricOffsetRad;
    private boolean drivingToPose;
    private boolean servoAtPositionB;
    /** True while {@link #twitchFlower()} was running on the last loop. */
    private boolean flowerTwitching;
    /** Time since the current flower twitch started. */
    private final ElapsedTime flowerTwitchTimer = new ElapsedTime();
    private double speedMultiplier = RobotConstants.Drive.DEFAULT_SPEED_MULTIPLIER;

    private long lastLoopNanos;

    /** Pose the follower was told it starts at, and where that pose came from. */
    private Pose startPose;
    private String startPoseSource = "";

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
        // default start pose.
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

        // Two-position servo, toggled with Gamepad 1 Cross. Start at POSITION_A.
        // Skipped entirely while FLOWER_SERVO_ENABLED is false.
        servoAtPositionB = false;
        if (FLOWER_SERVO_ENABLED) {
            servo = hardwareMap.get(Servo.class, RobotConstants.FlowerRamp.NAME);
            servo.setPosition(RobotConstants.FlowerRamp.POSITION_A);
        } else {
            servo = null;
        }

        // Turret aims at the Red HIVE from the follower's pose. Built after the follower and
        // the intake because its encoder is read through the front right drive motor port.
        // Zeroed here, so it must point straight ahead now. Skipped entirely while
        // TURRET_ENABLED is false.
        turret = TURRET_ENABLED ? new TurretSubsystem(hardwareMap) : null;

        // Flywheels: their RPM comes from ShooterCalculator every loop. The gate stays
        // closed (the constructor closes it); nothing in this OpMode opens it.
        outtake = SHOOTER_ENABLED ? new OuttakeSubsystem(hardwareMap) : null;

        drivingToPose = false;
        shotSpot = null;
        aligning = false;
        speedMultiplier = RobotConstants.Drive.DEFAULT_SPEED_MULTIPLIER;

        // Not needed until loop(), but this way the two pads are never null.
        readGamepads();

        writeInitTelemetry();
    }

    /**
     * Runs repeatedly between Init and Play. Nothing moves here: the turret servos are
     * still unpowered, so the turret can be turned by hand to check the encoder.
     */
    @Override
    public void init_loop() {
        if (turret != null) {
            readTurretZeroButton();
            // Read-only: updates the ticks without powering the servos.
            turret.refresh();
        }
        writeInitTelemetry();
    }

    /**
     * Tells the follower where the robot is starting.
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
     * Init screen: start pose, then the button list.
     * Called every init_loop because telemetry is cleared on each update.
     */
    private void writeInitTelemetry() {
        telemetry.addLine(displayName() + " ready");
        telemetry.addData("Start pose", startPoseSource);
        telemetry.addData("Start X / Y / Heading", "%.1f in / %.1f in / %.1f deg",
                startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
        if (turret != null) {
            telemetry.addData("Turret ticks (live)", turret.getCurrentTicks());
            telemetry.addData("Turret angle (deg, live)", "%.1f", turret.getCurrentAngleDeg());
            telemetry.addLine("  Turret zero was taken at Init: it must point STRAIGHT AHEAD."
                    + " Turn it LEFT by hand, ticks must go UP (else flip TurretSubsystem.ENCODER_REVERSED).");
            telemetry.addLine("  The turret starts moving by itself when you press Play. Hands clear.");
        } else {
            telemetry.addLine("Turret: DISABLED (TURRET_ENABLED = false)");
        }
        addControlsHelp(FLOWER_SERVO_ENABLED);
        addGamepadStatus();
        telemetry.update();
    }

    /** Gamepad 2 Dpad Up: the turret's current position becomes its zero (straight ahead). */
    private void readTurretZeroButton() {
        if (turretZeroToggle.update(operatorPad.dpad_up)) {
            turret.resetEncoderZero();
        }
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
     * @param flowerServo whether the flower servo is in use
     */
    protected void addControlsHelp(boolean flowerServo) {
        telemetry.addLine("G1: LX/LY drive, RX turn (robot-centric)");
        telemetry.addLine("G1: Dpad Up/Down = speed +/-  |  L1 hold = slow");
        telemetry.addLine("G1: Dpad Left = drive to top angle spot  |  Dpad Right = bottom angle spot");
        telemetry.addLine("G1: Square = drive to bottom shooting spot  |  Circle = drive to opposite pose  |  any stick cancels"
                + (flowerServo ? "  |  Cross = servo A/B  |  R2 hold = twitch flower" : ""));
        telemetry.addLine("G1: Triangle = align chassis to the hive on/off  |  turn stick cancels");
        telemetry.addLine("G2: Cross hold = intake  |  Triangle hold = reverse intake");
        telemetry.addLine("G2: Square hold = transfer  |  Circle hold = reverse transfer");
        telemetry.addLine("Turret tracks the Red HIVE from Play on (audience/scoring cell picked from the robot's Y)");
        telemetry.addLine("G2: Dpad Up = zero the turret here (it must point straight ahead)");
        telemetry.addLine("G2: L2 hold = open gate  |  R1 hold = shoot balls");
        telemetry.addLine("Outtake flywheels run the whole time after Play");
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
     * Resets the loop timer when the driver presses Play so the time spent
     * sitting in init does not show up on the first loop.
     */
    @Override
    public void start() {
        lastLoopNanos = System.nanoTime();
        // The autonomous pose has now been used. Clear it so a later practice
        // TeleOp does not silently start from an old autonomous end pose.
        blackboard.remove(RobotBlackboard.LAST_AUTO_POSE);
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



        // Check for driver cancel BEFORE scaling by activeSpeed so the stick
        // cancel threshold stays the same in slow mode and at low speed settings.
        if (drivingToPose && driverIsMoving(forward, strafe, turn)) {
            drivingToPose = false;
        }

        // ---- Chassis align to the hive (Gamepad 1 Triangle toggles) ----
        // The left stick still drives while aligning; the turn stick hands control back.
        // Checked here, before speed scaling, like the cancel above.
        if (alignToggle.update(driverPad.triangle)) {
            if (aligning) {
                stopAlign();
            } else {
                startAlign();
            }
        } else if (aligning
                && Math.abs(turn) > RobotConstants.Drive.AUTOMATION_CANCEL_DEADZONE) {
            stopAlign();
        }

        boolean slowMode = driverPad.left_bumper;
        double activeSpeed = slowMode ? RobotConstants.Drive.SLOW_MODE_MULTIPLIER : speedMultiplier;
        forward *= activeSpeed;
        strafe *= activeSpeed;
        turn *= activeSpeed;

        // Share (labeled Create on a PS5 controller) resets the Pinpoint pose to the
        // requested known position.
        // Cancel automation first so it cannot immediately drive away from the reset pose.
        if (backToggle.update(driverPad.share)) {
            stopAlign();
            drivingToPose = false;
            follower.setPose(new Pose(11, 60, Math.toRadians(0.0)));
            follower.manual(0.0, 0.0, 0.0);
            fieldCentricOffsetRad = 0.0;
        }

        // ---- Optional drive-to-pose (each button needs its OWN edge detector) ----
        // Gamepad 1 D-pad Left/Right: drive to the top/bottom angle pose.
        if (topAngleShootToggle.update(driverPad.dpad_left)) {
            stopAlign();
            startDriveToShot(ShotSpot.TOP_ANGLE_SHOOT);
        }
        if (bottomAngleShootToggle.update(driverPad.dpad_right)) {
            stopAlign();
            startDriveToShot(ShotSpot.BOTTOM_ANGLE_SHOOT);
        }

        // Gamepad 1 Square: drive to the bottom spot.
        if (homeToggle.update(driverPad.square)) {
            stopAlign();
            startDriveToShot(ShotSpot.BOTTOM_SHOOT);
        }

        // Gamepad 1 Circle: drive to the opposite start pose.
        if (opposeToggle.update(driverPad.circle)) {
            stopAlign();
            startDriveToShot(ShotSpot.OPPOSE_POSE);
        }

        // ---- Drive ----
        if (drivingToPose) {
            if (!follower.isBusy()) {
                drivingToPose = false;
                follower.manual(0.0, 0.0, 0.0);
            }
        } else {
            if (aligning) {
                // Not scaled by slow mode: a scaled-down turn could be too weak to move.
                turn = chassisAligner.turnPower(follower.pose());
            }
            commandManualDrive(forward, strafe, turn);
        }

        // ---- Flower ramp servo (Gamepad 1 Cross toggles, R2 hold twitches) ----
        if (servo != null) {
            if (servoToggle.update(driverPad.cross)) {
                servoAtPositionB = !servoAtPositionB;
            }
            if (driverPad.right_trigger > RobotConstants.Intake.TRIGGER_DEADZONE) {
                twitchFlower();
            } else {
                flowerTwitching = false;
                // Sent every loop so a position edited in Panels moves the servo right away.
                servo.setPosition(servoAtPositionB
                        ? RobotConstants.FlowerRamp.POSITION_B
                        : RobotConstants.FlowerRamp.POSITION_A);
            }
        }

        // ---- Shoot balls (Gamepad 2 R1, the right bumper) ----
        // Repeat the sequence while held. Face buttons and L2 are ignored while
        // shooting, and releasing R1 cancels the sequence and stops the feed.
        boolean shooting = false;
        if (outtake != null) {
            boolean shootPressed = operatorPad.right_bumper;
            shooting = isShootActive();
            if (shootPressed && !shooting) {
                activeShoot = com.pedropathing.ivy.groups.Groups.loop(shootBalls());
                schedule(activeShoot);
                shooting = true;
            } else if (!shootPressed && shooting) {
                Scheduler.cancel(activeShoot);
                intake.stop();
                outtake.setGateOpen(false);
                shooting = false;
            }

            // ---- Flywheels ----
            // They stay on for the whole TeleOp, including during shoot. Their RPM follows
            // the distance to the hive from ShooterCalculator physics. With the calculator
            // switched off it follows the measured ShooterRPMTable instead, except at a shot
            // spot picked with a drive-to-pose button that has its own RPM set.
            if (shotSpot != null && !drivingToPose
                    && follower.pose().distance(shotSpot.pose)
                    > RobotConstants.ShotSpots.RELEASE_DISTANCE_INCHES) {
                shotSpot = null;
            }
            if (usingShooterCalculator()) {
                // Shot spots do not change the flywheels while the calculator is in use.
                outtake.outtakeAt(calculatorRpmFor(follower.pose()),
                        RobotConstants.Outtake.SHOOTER_CALCULATOR_KP);
            } else if (usingShotSpot()) {
                outtake.outtakeAt(shotSpot.rpm.getAsDouble(), shotSpot.kp.getAsDouble());
            } else {
                outtake.outtakeFrom(follower.pose());
            }
        }

        // ---- Intake / transfer / gate (Gamepad 2 L2 holds the gate open) ----
        if (!shooting) {
            updateIntakeFromGamepad();
            if (outtake != null) {
                outtake.setGateOpen(
                        operatorPad.left_trigger > RobotConstants.Intake.TRIGGER_DEADZONE);
            }
        }

        // ---- Hardware write ----
        Scheduler.execute();
        intake.update();
        if (outtake != null) {
            outtake.update();
        }
        follower.update();
        // Aim with the freshest pose, every loop.
        if (turret != null) {
            readTurretZeroButton();
            turret.update(follower.pose());
        }

        // ---- Telemetry ----
        writeTelemetry(slowMode);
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
        if (turret != null) {
            turret.stop();
        }
        if (outtake != null) {
            outtake.stop();
            outtake.update();
        }
        if (follower != null) {
            follower.manual(0.0, 0.0, 0.0);
            follower.update();
        }
    }

    /** True when the picked shot spot has its own RPM; with 0 the table is used. */
    private boolean usingShotSpot() {
        return shotSpot != null && shotSpot.rpm.getAsDouble() > 0.0
                && !ShooterRPMTable.TUNING_MODE;
    }

    /** True when the flywheel RPM comes from {@link ShooterCalculator} rather than the table. */
    private boolean usingShooterCalculator() {
        return RobotConstants.Outtake.USE_SHOOTER_CALCULATOR && !ShooterRPMTable.TUNING_MODE;
    }

    /** Drives to a shot spot and switches the flywheels to its RPM and Kp. */
    private void startDriveToShot(ShotSpot spot) {
        shotSpot = spot;
        startDriveToPose(spot.pose);
    }

    /**
     * TeleOp shoot sequence: wait for the already-running flywheels to be at speed (and the
     * turret to be aimed), open the gate, feed with intake and transfer, then stop the feed
     * and close the gate. The flywheels are left running.
     *
     * <p>The readiness wait has a timeout of the longer subsystem limit, so a slow flywheel
     * or a turret that never settles delays the shot but cannot block it forever.
     */
    private Command shootBalls() {
        return sequential(
                // Do not push balls into the closed gate while waiting.
                race(
                        waitUntil(() -> outtake.atSpeed() && turretReadyToShoot()),
                        waitMs(RobotConstants.Auto.SPIN_UP_TIMEOUT_MS)
                ),
                instant(() -> outtake.setGateOpen(true)),
                waitMs(RobotConstants.Auto.GATE_OPEN_WAIT_MS),
                instant(() -> {
                    intake.intake();
                    intake.transfer();
                }),
                waitMs(RobotConstants.Auto.FEED_TIME_MS),
                instant(() -> {
                    intake.stop();
                    outtake.setGateOpen(false);
                })
        );
    }

    /** @return true if there is no turret or it is within its deadband of the target */
    private boolean turretReadyToShoot() {
        return turret == null || turret.isOnTarget();
    }

    /** @return true if the shoot-balls Ivy command is still scheduled or running */
    private boolean isShootActive() {
        return activeShoot != null
                && (Scheduler.isScheduled(activeShoot) || Scheduler.isRunning(activeShoot));
    }

    /**
     * Flywheel RPM from {@link ShooterCalculator} for the hive on the robot's half of the
     * field (Y below the switch line is the Red hive, the same split the turret uses),
     * kept inside the table's MIN_RPM to MAX_RPM. Where the calculator has no valid shot
     * (too close to the hive, or bad constants) the {@link ShooterRPMTable} RPM is used, so
     * the flywheels never drop to zero mid-match.
     */
    private double calculatorRpmFor(Pose pose) {
        calculatorTargetIsRed = pose.y() < RobotConstants.ChassisAlign.SIDE_SWITCH_Y_INCHES;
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
     * Twitches the flower servo between position B and the twitch position, switching every
     * {@link RobotConstants.FlowerRamp#TWITCH_INTERVAL_MS}. Call it every loop for as long
     * as the servo should twitch; the first call starts with a move to the twitch
     * position. Does not block.
     */
    private void twitchFlower() {
        if (!flowerTwitching) {
            flowerTwitching = true;
            flowerTwitchTimer.reset();
        }
        long step = (long) (flowerTwitchTimer.milliseconds()
                / RobotConstants.FlowerRamp.TWITCH_INTERVAL_MS);
        servo.setPosition(step % 2 == 0
                ? RobotConstants.FlowerRamp.TWITCH_POSITION
                : RobotConstants.FlowerRamp.POSITION_B);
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
     * Gamepad 1 Triangle: starts turning the chassis toward the hive side on the robot's half of
     * the field. Ends any drive-to-pose.
     */
    private void startAlign() {
        aligning = true;
        drivingToPose = false;
        chassisAligner.start(
                follower.pose().y() >= RobotConstants.ChassisAlign.SIDE_SWITCH_Y_INCHES);
    }

    /** Gives turning back to the driver. Does nothing if not aligning. */
    private void stopAlign() {
        aligning = false;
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
     */
    private void updateIntakeFromGamepad() {
        if (operatorPad.triangle) {
            intake.reverse();
        } else if (operatorPad.cross) {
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
     * One telemetry.update() per loop, as required by the Driver Station.
     *
     * @param slowMode whether the slow-mode bumper is held this loop
     */
    private void writeTelemetry(boolean slowMode) {
        long now = System.nanoTime();
        double loopMs = (now - lastLoopNanos) / 1_000_000.0;
        lastLoopNanos = now;

        Pose pose = follower.pose();
        if (turret != null) {
            telemetry.addData("Turret target CELL", "%s (%.2f, %.2f)", turret.getTargetCell(),
                    turret.getTargetX(), turret.getTargetY());
            telemetry.addData("Turret ticks", "current %d / target %.0f / error %.0f",
                    turret.getCurrentTicks(), turret.getTargetTicks(), turret.getTickError());
            telemetry.addData("Turret angle (deg)", "%.1f now / %.1f target, power %.2f",
                    turret.getCurrentAngleDeg(), turret.getRelativeAngleDeg(), turret.getPower());
        } else {
            telemetry.addData("Turret", "DISABLED (TURRET_ENABLED = false)");
        }
        if (outtake != null) {
            if (usingShooterCalculator()) {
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
            } else if (usingShotSpot()) {
                telemetry.addData("Shooter spot", "%s: %.0f RPM, Kp L %.5f / R %.5f",
                        shotSpot, outtake.getTargetRpm(), outtake.getLeftKp(), outtake.getRightKp());
            } else {
                ShooterRPMTable.addTelemetry(telemetry, pose);
            }
            telemetry.addData("Outtake Motor", outtake.getMotorState());
            telemetry.addData("Outtake RPM (L/R)", "%.0f / %.0f (target=%.0f, atSpeed=%b)",
                    outtake.getLeftRpm(), outtake.getRightRpm(), outtake.getTargetRpm(),
                    outtake.atSpeed());
            telemetry.addData("Outtake Vbat / command (L/R)", "%.2f V / %.2f V, %.2f V",
                    outtake.getBatteryVoltage(), outtake.getLeftVoltageCommand(),
                    outtake.getRightVoltageCommand());
            if (!outtake.getControllerFault().isEmpty()) {
                telemetry.addData("Outtake controller fault", outtake.getControllerFault());
            }
            telemetry.addData("Outtake Gate", outtake.isGateOpen() ? "OPEN" : "CLOSED");
            telemetry.addData("Shoot balls", isShootActive() ? "RUNNING" : "OFF");
        } else {
            telemetry.addData("Shooter", "DISABLED (SHOOTER_ENABLED = false)");
        }
        if (aligning) {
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
                : pose.y() >= RobotConstants.ChassisAlign.SIDE_SWITCH_Y_INCHES);
        telemetry.addData("X (in)", pose.x());
        telemetry.addData("Y (in)", pose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(pose.heading()));
        telemetry.addData("Start pose was", startPoseSource);
        telemetry.addData("Drive mode", fieldCentric ? "FIELD" : "ROBOT");
        telemetry.addData("Drive speed", "%.0f%%", speedMultiplier * 100.0);
        telemetry.addData("Slow mode", slowMode ? "ON" : "OFF");
        telemetry.addData("Intake", intake.getState());
        telemetry.addData("Transfer", intake.getTransferState());
        telemetry.addData("Servo", servo == null
                ? "DISABLED"
                : flowerTwitching
                ? "TWITCHING"
                : (servoAtPositionB ? "POSITION_B" : "POSITION_A"));
        addGamepadStatus();
        telemetry.addData("Drive to pose", drivingToPose ? "FOLLOWING" : "OFF");
        telemetry.addData("Loop (ms)", loopMs);
        telemetry.update();
    }
}
