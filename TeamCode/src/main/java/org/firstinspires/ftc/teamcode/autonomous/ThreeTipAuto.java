package org.firstinspires.ftc.teamcode.autonomous;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.misc.RobotBlackboard;
import org.firstinspires.ftc.teamcode.outtake.ShooterCalculator;
import org.firstinspires.ftc.teamcode.outtake.ShooterRPMTable;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Autonomous(name = "3tipAuto", group = "Autonomous",
        preselectTeleOp = RobotConstants.OpModeNames.TELEOP_AFTER_AUTO)
public class ThreeTipAuto extends LinearOpMode {

    /**
     * True builds the turret for this autonomous. It stays switched off (servos stopped) from
     * Play until the {@link #turretOn()} step of {@link #autoRoutine()}, and tracks the hive
     * from there on. Point it straight forward before Play: that is where its zero is taken.
     * While {@code false} the turret servos are never touched and only the encoder is read,
     * so TeleOp knows the turret's real angle afterwards.
     */
    private static final boolean TURRET_ENABLED = true;

    /** False from Play until {@link #turretOn()} runs; while false the turret does not move. */
    private boolean turretOn = false;

    private Follower follower;
    private IntakeSubsystem intake;
    private OuttakeSubsystem outtake;
    private TurretSubsystem turret;
    private Servo flowerServo;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // The path points. They come from RobotConstants.ThreeTipAutoPoints (editable in Panels) and
    // are rebuilt by refreshPoints() while waiting for Play and when Play is pressed, so they
    // are not final. Control points only use X and Y (a Bezier control point has no heading).
    private Pose start;
    private Pose point1;
    private Pose point1Control1;
    private Pose point2;
    private Pose point2Control1;
    private Pose point3;
    private Pose point4;
    private Pose point4Control1;
    private Pose point5;
    private Pose point5Control1;
    private Pose point6;
    private Pose point6Control1;
    private Pose point7;
    private Pose park;
    private Pose parkControl1;

    /**
     * True until the first shot is done; while true the flywheels use FIRST_SHOT_RPM and
     * FIRST_SHOT_P from {@link RobotConstants.ThreeTipAutoPoints}. Later shots use the shooter
     * calculator with the shot efficiency.
     */
    private boolean firstShotSettings = true;

    /**
     * While true (and the first shot settings are off) the flywheels use SECOND_SHOT_RPM and
     * SECOND_SHOT_P from {@link RobotConstants.ThreeTipAutoPoints}. It is switched on in
     * {@link #autoRoutine()} after the shot at point 2.
     */
    private boolean secondShotSettings = false;

    /**
     * Shot efficiency set by {@link #setShotEfficiency(double)} for this autonomous only.
     * {@code NaN} means "not set": {@link RobotConstants.Outtake#SHOT_EFFICIENCY} is used.
     */
    private double shotEfficiencyOverride = Double.NaN;

    // The start pose last given to the follower, so an edit of it can be detected.
    private boolean startApplied = false;
    private double appliedStartX;
    private double appliedStartY;
    private double appliedStartHeadingDeg;

    /** Rebuilds every point from the live values in {@link RobotConstants.ThreeTipAutoPoints}. */
    private void refreshPoints() {
        start = poseFactory.of(RobotConstants.ThreeTipAutoPoints.START_X, RobotConstants.ThreeTipAutoPoints.START_Y, RobotConstants.ThreeTipAutoPoints.START_HEADING_DEG);
        point1 = poseFactory.of(RobotConstants.ThreeTipAutoPoints.POINT1_X, RobotConstants.ThreeTipAutoPoints.POINT1_Y, RobotConstants.ThreeTipAutoPoints.POINT1_HEADING_DEG);
        point1Control1 = poseFactory.of(RobotConstants.ThreeTipAutoPoints.POINT1_CONTROL1_X, RobotConstants.ThreeTipAutoPoints.POINT1_CONTROL1_Y, 0);
        point2 = poseFactory.of(RobotConstants.ThreeTipAutoPoints.POINT2_X, RobotConstants.ThreeTipAutoPoints.POINT2_Y, RobotConstants.ThreeTipAutoPoints.POINT2_HEADING_DEG);
        point2Control1 = poseFactory.of(RobotConstants.ThreeTipAutoPoints.POINT2_CONTROL1_X, RobotConstants.ThreeTipAutoPoints.POINT2_CONTROL1_Y, 0);
        point3 = poseFactory.of(RobotConstants.ThreeTipAutoPoints.POINT3_X, RobotConstants.ThreeTipAutoPoints.POINT3_Y, RobotConstants.ThreeTipAutoPoints.POINT3_HEADING_DEG);
        point4 = poseFactory.of(RobotConstants.ThreeTipAutoPoints.POINT4_X, RobotConstants.ThreeTipAutoPoints.POINT4_Y, RobotConstants.ThreeTipAutoPoints.POINT4_HEADING_DEG);
        point4Control1 = poseFactory.of(RobotConstants.ThreeTipAutoPoints.POINT4_CONTROL1_X, RobotConstants.ThreeTipAutoPoints.POINT4_CONTROL1_Y, 0);
        point5 = poseFactory.of(RobotConstants.ThreeTipAutoPoints.POINT5_X, RobotConstants.ThreeTipAutoPoints.POINT5_Y, RobotConstants.ThreeTipAutoPoints.POINT5_HEADING_DEG);
        point5Control1 = poseFactory.of(RobotConstants.ThreeTipAutoPoints.POINT5_CONTROL1_X, RobotConstants.ThreeTipAutoPoints.POINT5_CONTROL1_Y, 0);
        point6 = poseFactory.of(RobotConstants.ThreeTipAutoPoints.POINT6_X, RobotConstants.ThreeTipAutoPoints.POINT6_Y, RobotConstants.ThreeTipAutoPoints.POINT6_HEADING_DEG);
        point6Control1 = poseFactory.of(RobotConstants.ThreeTipAutoPoints.POINT6_CONTROL1_X, RobotConstants.ThreeTipAutoPoints.POINT6_CONTROL1_Y, 0);
        point7 = poseFactory.of(RobotConstants.ThreeTipAutoPoints.POINT7_X, RobotConstants.ThreeTipAutoPoints.POINT7_Y, RobotConstants.ThreeTipAutoPoints.POINT7_HEADING_DEG);
        park = poseFactory.of(RobotConstants.ThreeTipAutoPoints.PARK_X, RobotConstants.ThreeTipAutoPoints.PARK_Y, RobotConstants.ThreeTipAutoPoints.PARK_HEADING_DEG);
        parkControl1 = poseFactory.of(RobotConstants.ThreeTipAutoPoints.PARK_CONTROL1_X, RobotConstants.ThreeTipAutoPoints.PARK_CONTROL1_Y, 0);
    }

    /**
     * Re-reads the points from Panels and, the first time and whenever the START values
     * were edited, gives the follower (and the TeleOp hand-off) the new start pose. The
     * follower is only touched when the start changed, not on every loop.
     */
    private void syncStartPose() {
        refreshPoints();
        if (!startApplied
                || RobotConstants.ThreeTipAutoPoints.START_X != appliedStartX
                || RobotConstants.ThreeTipAutoPoints.START_Y != appliedStartY
                || RobotConstants.ThreeTipAutoPoints.START_HEADING_DEG != appliedStartHeadingDeg) {
            follower.setPose(start);
            follower.update();
            // Hand-off to TeleOp starts at the auto start pose, in case auto is
            // stopped before it ever moves.
            blackboard.put(RobotBlackboard.LAST_AUTO_POSE, start);
            appliedStartX = RobotConstants.ThreeTipAutoPoints.START_X;
            appliedStartY = RobotConstants.ThreeTipAutoPoints.START_Y;
            appliedStartHeadingDeg = RobotConstants.ThreeTipAutoPoints.START_HEADING_DEG;
            startApplied = true;
        }
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                // Preload: FIRST_SHOT_RPM and FIRST_SHOT_P (see setShooterTarget).
                firstShootBalls(),

                // Garden.
                runIntakeAndTransfer(),
                follow(follower, Paths.curve(start, point1Control1, point1).linear(start, point1)),
                turretOn(),
                waitMs(750),
                stopIntakeAndTransfer(),

                // To the top flower: shoot the garden balls, then intake the flower.
                follow(follower, Paths.curve(point1, point2Control1, point2).linear(point1, point2)),
                parallel(
                        shootBalls(),
                        flowerPositionD()
                ),
                gateOpen(),
                instant(() -> firstShotSettings = false),
                instant(() -> secondShotSettings = true),
                runIntakeAndTransfer(),
                follow(follower, Paths.line(point2, point3).linear(point2, point3)),
                waitMs(1300),
                gateClose(),
                instant(() -> secondShotSettings = false),
                instant(() -> firstShotSettings = true),

                // alliance ball pickup
                turretStraightAhead(),
                parallel(
                        follow(follower, Paths.curve(point3, point4Control1, point4).linear(point3, point4)),
                        flowerPositionA()
                ),
                stopIntakeAndTransfer(),

                // Back down to the bottom shoot, and pick up bottom flower
                follow(follower, Paths.curve(point4, point5Control1, point5).linear(point4, point5)),
                parallel(
                        shootBalls(),
                        flowerPositionD()
                ),
                runIntakeAndTransfer(),
                follow(follower, Paths.curve(point5, point6Control1, point6).linear(point5, point6)),
                waitMs(1300),
                stopIntakeAndTransfer(),

                parallel(
                        follow(follower, Paths.line(point6, point7).linear(point6, point7)),
                        flowerPositionA()
                ),
                shootBalls(),

                follow(follower, Paths.curve(point7, parkControl1, park).linear(point7, park)),
                turretStraightAhead()
        );
    }

    /** Moves the flower servo to position A (the flower-up pose). */
    public Command flowerPositionA() {
        return instant(() -> flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP));
    }

    public Command flowerPositionC() {
        return instant(() -> flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_DOWN));
    }

    /** Moves the flower servo to position D (the flower-down pose). */
    public Command flowerPositionD() {
        return instant(() -> flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_DOWN));
    }

    /** Starts both the intake and transfer motors. */
    public Command runIntakeAndTransfer() {
        return instant(() -> {
            intake.intake();
            intake.transfer();
        });
    }

    /** Stops both the intake and transfer motors. */
    public Command stopIntakeAndTransfer() {
        return instant(() -> intake.stop());
    }

    /**
     * Shoots the balls currently held by the robot:
     * <ol>
     *   <li>ends the turret's start-angle hold, so it tracks the hive,</li>
     *   <li>waits until both flywheels are at speed AND the turret is aimed at the hive, both
     *       at the same time. The wait gives up after the longer of
     *       {@link RobotConstants.Auto#SPIN_UP_TIMEOUT_MS} and
     *       {@link RobotConstants.Turret#AIM_WAIT_TIMEOUT_MS}, so a slow flywheel or a turret
     *       that never settles cannot stall the whole autonomous,</li>
     *   <li>opens the gate and waits for the servo to move,</li>
     *   <li>runs the intake and transfer inward for
     *       {@link RobotConstants.Auto#FEED_TIME_MS} to feed the balls,</li>
     *   <li>stops the intake and transfer and closes the gate. The flywheels run from Play
     *       until the auto ends.</li>
     * </ol>
     *
     * <p>Use it inside {@link #autoRoutine()}, e.g. after a {@code follow(...)}.
     * The robot does not drive while this runs.
     */
    private Command TrackShootBalls() {
        return sequential(
                // The turret may still be held at its start angle: from the first shot on it
                // tracks the hive. Does nothing if the hold is not active.
                instant(() -> {
                    if (turret != null) {
                        turret.releaseStartAngle();
                    }
                }),
                // Do not push balls into the closed gate while waiting.
                race(
                        waitUntil(() -> outtake.atSpeed() && turretReadyToShoot()),
                        waitMs(Math.max(RobotConstants.Auto.SPIN_UP_TIMEOUT_MS,
                                RobotConstants.Turret.AIM_WAIT_TIMEOUT_MS))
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

    /**
     * @return {@code true} if the shot does not need to wait for the turret: there is no
     *         turret, it is still off, it is aimed at the hive, it is not tracking, or a fault has stopped it
     *         (it will not get any closer by waiting)
     */
    private boolean turretReadyToShoot() {
        return turret == null
                || !turretOn
                || turret.getMode() != TurretSubsystem.TurretMode.TRACKING
                || turret.hasEncoderFault()
                || turret.isAimedAtTarget();
    }

    public Command firstShootBalls() {
        return sequential(
                instant(() -> {
                    // The turret may be held at its start angle; from the first shot it tracks the hive.
                    if (turret != null) {
                        turret.releaseStartAngle();
                    }
                    setShooterTarget(follower.pose());
                }),
                race(
                        waitUntil(() -> outtake.atSpeed()),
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

    public Command shootBalls() {
        return sequential(
                instant(() -> {
                    // The turret may be held at its start angle; from the first shot it tracks the hive.
                    if (turret != null) {
                        turret.releaseStartAngle();
                    }
                    setShooterTarget(follower.pose());
                }),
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

    public Command gateOpen(){
        return sequential(
                instant(() -> outtake.setGateOpen(true))
        );
    }

    public Command gateClose(){
        return sequential(
                instant(() -> outtake.setGateOpen(false))
        );
    }

    /**
     * Changes the shot efficiency used by the shooter calculator from this step of the
     * autonomous on. Put it in {@link #autoRoutine()} before the shot it is for, e.g.
     * <pre>
     *     setShotEfficiency(0.92),
     *     shootBalls(),
     * </pre>
     * It stays in use for every later shot until it is changed again or
     * {@link #resetShotEfficiency()} runs. Only this autonomous is affected: the value in
     * {@link RobotConstants.Outtake#SHOT_EFFICIENCY} is not changed.
     *
     * <p>A LOWER efficiency gives a HIGHER flywheel RPM (RPM = calculated RPM / efficiency):
     * lower it if the shot falls short, raise it if the shot goes long. The flywheels take
     * the new speed on the next loop, and {@link #shootBalls()} waits for them to reach it.
     *
     * @param efficiency fraction of the wheel speed that reaches the POLLEN, above 0
     *                   (1.0 = all of it). 0, a negative value or NaN goes back to the
     *                   value in RobotConstants.
     */
    public Command setShotEfficiency(double efficiency) {
        return instant(() -> shotEfficiencyOverride = efficiency > 0.0 ? efficiency : Double.NaN);
    }

    /**
     * Stops tracking the hive and turns the turret to 0: straight ahead on the robot, the
     * way it pointed when its zero was taken. It holds that until
     * The shot is then aimed by the robot's heading alone.
     */
    public Command turretStraightAhead() {
        return instant(() -> {
            if (turret != null) {
                turret.setHomeAngle(0.0);
                turret.setMode(TurretSubsystem.TurretMode.HOME);
            }
        });
    }

    public Command turretShootAhead() {
        return instant(() -> {
            if (turret != null) {
                turret.setHomeAngle(86.2);
                turret.setMode(TurretSubsystem.TurretMode.HOME);
            }
        });
    }

    /**
     * Switches the turret on: from this step of {@link #autoRoutine()} it tracks the hive.
     * Before it the turret is off and does not move, and shots do not wait for it.
     */
    public Command turretOn() {
        return instant(() -> {
            turretOn = true;
            if (turret != null) {
                turret.setEnabled(true);
                turret.setMode(TurretSubsystem.TurretMode.TRACKING);
            }
        });
    }

    /** Makes the turret track the hive again after {@link #turretStraightAhead()}. */
    public Command turretTrackHive() {
        return instant(() -> {
            if (turret != null) {
                turret.setMode(TurretSubsystem.TurretMode.TRACKING);
            }
        });
    }

    /** Goes back to the shot efficiency in {@link RobotConstants.Outtake#SHOT_EFFICIENCY}. */
    public Command resetShotEfficiency() {
        return instant(() -> shotEfficiencyOverride = Double.NaN);
    }

    /** @return the shot efficiency in use right now: the one set in this auto, else the RobotConstants one */
    private double shotEfficiency() {
        return Double.isNaN(shotEfficiencyOverride)
                ? RobotConstants.Outtake.SHOT_EFFICIENCY
                : shotEfficiencyOverride;
    }

    /**
     * Keeps the flywheel target current with the robot's position. Until the first shot is
     * done it is the fixed FIRST_SHOT_RPM and FIRST_SHOT_P from
     * {@link RobotConstants.ThreeTipAutoPoints}; after that the calculator is used, with the
     * measured table as a fallback for invalid shots.
     */
    private void setShooterTarget(Pose pose) {
        if (firstShotSettings) {
            outtake.outtakeAt(RobotConstants.ThreeTipAutoPoints.FIRST_SHOT_RPM,
                    RobotConstants.ThreeTipAutoPoints.FIRST_SHOT_P);
            return;
        }
        if (secondShotSettings) {
            outtake.outtakeAt(RobotConstants.ThreeTipAutoPoints.SECOND_SHOT_RPM,
                    RobotConstants.ThreeTipAutoPoints.SECOND_SHOT_P);
            return;
        }
        if (false || ShooterRPMTable.TUNING_MODE) {
            outtake.outtakeFrom(pose);
            return;
        }

        boolean isRedAlliance =
                pose.y() < RobotConstants.Turret.SIDE_SWITCH_Y_INCHES;
        double rpm = ShooterCalculator.calculateRPM(
                pose.x(),
                pose.y(),
                isRedAlliance,
                RobotConstants.Outtake.FLYWHEEL_DIAMETER_INCHES,
                shotEfficiency());
        if (!(rpm > 0.0) || Double.isInfinite(rpm) || Double.isNaN(rpm)) {
            rpm = ShooterRPMTable.rpmFor(pose);
        } else {
            rpm = Range.clip(rpm, ShooterRPMTable.MIN_RPM, ShooterRPMTable.MAX_RPM);
        }
        outtake.outtakeAt(rpm, RobotConstants.Outtake.SHOOTER_CALCULATOR_KP);
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        intake = new IntakeSubsystem(hardwareMap);
        outtake = new OuttakeSubsystem(hardwareMap);
        flowerServo = hardwareMap.get(Servo.class, RobotConstants.FlowerRamp.NAME);
        flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP);
        follower = Constants.create(hardwareMap);
        // Builds the points from Panels and gives the follower the start pose (and records
        // it as the TeleOp hand-off pose in case auto is stopped before it ever moves).
        syncStartPose();

        // Limelight, for the start pose check on this init screen only. It is not used after Play.
        LimelightSubsystem limelight = new LimelightSubsystem(hardwareMap);

        // Turret: built AFTER the follower, because its encoder is read through a
        // drive motor port (Turret.ENCODER_PORT). Not built at all while disabled.
        // It is switched off here and stays off until the turretOn() step of the routine.
        if (TURRET_ENABLED) {
            turret = new TurretSubsystem(hardwareMap);
            turret.setMode(TurretSubsystem.TurretMode.TRACKING);
            turret.setEnabled(false);
        }

        // While waiting for Play, keep declaring "where the turret points now" as
        // straight forward, so the zero is the one at the moment Play is pressed.
        // The turret must be facing the same way as the robot then. TeleOp restores
        // this zero, so it knows where the turret really points after autonomous.
        while (opModeInInit()) {
            int turretZeroTicks;
            if (turret != null) {
                turret.resetAngle();
                turretZeroTicks = turret.getZeroOffsetTicks();
            } else {
                // Read-only: the turret servos are not looked up or powered.
                turretZeroTicks = TurretSubsystem.readEncoderTicks(hardwareMap);
            }
            if (isStopRequested()) {
                // Stop interrupts the hub read and the SDK then returns 0 instead of
                // the real count. Keep the last good count.
                break;
            }
            blackboard.put(RobotBlackboard.LAST_AUTO_TURRET_ZERO_TICKS, turretZeroTicks);
            // Pick up path points edited in Panels (a changed start pose moves the follower).
            syncStartPose();
            // Same for the flower ramp's starting position.
            flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP);

            telemetry.addLine("3tipAuto ready");
            // Start pose check: OK / WARNING / NO TAG from the hive AprilTags. It only reports:
            // the pose is not changed and Play is not held up.
            limelight.addStartCheck(telemetry, start);
            telemetry.addLine("Path points: edit them in Panels (RobotConstants > ThreeTipAutoPoints)"
                    + " before Play.");

            telemetry.addData("Start X / Y / Heading", "%.1f in / %.1f in / %.1f deg",
                    RobotConstants.ThreeTipAutoPoints.START_X,
                    RobotConstants.ThreeTipAutoPoints.START_Y,
                    RobotConstants.ThreeTipAutoPoints.START_HEADING_DEG);
            if (turret == null) {
                telemetry.addLine("Turret: DISABLED in this auto (TURRET_ENABLED = false)");
            } else {
                telemetry.addLine("Turret: off at Play, starts tracking at the turretOn() step");
            }
            telemetry.addLine("Point the turret STRAIGHT FORWARD (same way as the robot)."
                    + " Its zero is taken when you press Play.");

            telemetry.addData("Turret encoder", "port '%s', ticks %d",
                    RobotConstants.Turret.ENCODER_PORT, turretZeroTicks);
            telemetry.addData("TeleOp after this auto", RobotConstants.OpModeNames.TELEOP_AFTER_AUTO);
            telemetry.update();
            sleep(20);
        }
        // The camera was only for the init screen: stop asking it for frames.
        limelight.stop();
        if (isStopRequested()) {
            return;
        }
        // Final read of the Panels values: every path below is built from them right now.
        syncStartPose();
        // Turn the turret to its start angle and hold it until the first shot.
        if (turret != null) {
            turret.holdStartAngle();
        }
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            // Save the latest pose every loop so TeleOp starts from wherever
            // autonomous ended, even if it is stopped early or times out.
            // A Stop can interrupt the Pinpoint read and return invalid values,
            // so do not overwrite the last good pose (and do not aim with it).
            if (!isStopRequested()) {
                blackboard.put(RobotBlackboard.LAST_AUTO_POSE, follower.pose());
                // Aim at the hive; the robot's Y picks the top or bottom side.
                if (turret != null) {
                    turret.update(follower.pose());
                }
                // Flywheels track the robot's current shot target throughout the auto.
                setShooterTarget(follower.pose());
            }
            Scheduler.execute();
            // Apply whatever the commands requested this loop to the hardware.
            intake.update();
            outtake.update();

            if (turret != null) {
                turret.addTelemetry(telemetry);
            } else {
                telemetry.addData("Turret", "DISABLED (TURRET_ENABLED = false)");
            }
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("Outtake RPM (L/R)", "%.0f / %.0f (atSpeed=%b)",
                    outtake.getLeftRpm(), outtake.getRightRpm(), outtake.atSpeed());
            if (firstShotSettings) {
                telemetry.addData("Shooter", "FIRST SHOT values: %.0f RPM, P %.5f",
                        RobotConstants.ThreeTipAutoPoints.FIRST_SHOT_RPM,
                        RobotConstants.ThreeTipAutoPoints.FIRST_SHOT_P);
            }
            telemetry.addData("Shot efficiency", "%.3f (%s)", shotEfficiency(),
                    Double.isNaN(shotEfficiencyOverride) ? "RobotConstants" : "set in this auto");
            telemetry.addData("Outtake target RPM", "%.0f", outtake.getTargetRpm());
            telemetry.addData("Outtake Gate", outtake.isGateOpen() ? "OPEN" : "CLOSED");
            // The last position sent to the servo, not a measurement of where it is.
            telemetry.addData("Flower servo command", "%.2f", flowerServo.getPosition());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        // Ends any path still running, so a Stop during the slowed curve cannot leave its
        // speed limit on for later OpModes.
        follower.stop();
        outtake.stop();
        flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP);
        if (turret != null) {
            turret.stop();
        }
    }
}
