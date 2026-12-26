package org.firstinspires.ftc.teamcode;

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
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * {@link TurretAuto} with its own flywheel RPM and P for every shot, instead of one value
 * for the first shots and the shooter calculator after them. The route is the same. Its
 * path points and shot values are a separate set, {@link RobotConstants.TurretAuto2Points},
 * so editing them does not change TurretAuto.
 *
 * <p>The four shots and their values (Panels: RobotConstants > TurretAuto2Points):
 * <ol>
 *   <li>at the start pose: START_SHOT_RPM, START_SHOT_P</li>
 *   <li>at point 3: POINT3_SHOT_RPM, POINT3_SHOT_P</li>
 *   <li>at point 3 again, after the point 4 and 5 pickup: POINT3_SECOND_SHOT_RPM,
 *       POINT3_SECOND_SHOT_P</li>
 *   <li>at point 6: POINT6_SHOT_RPM, POINT6_SHOT_P</li>
 * </ol>
 */
@Autonomous(name = "TurretAuto2", group = "Autonomous",
        preselectTeleOp = RobotConstants.OpModeNames.TELEOP_AFTER_AUTO)
public class TurretAuto2 extends LinearOpMode {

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

    // The path points. They come from RobotConstants.TurretAuto2Points (editable in Panels) and
    // are rebuilt by refreshPoints() while waiting for Play and when Play is pressed, so they
    // are not final. Control points only use X and Y (a Bezier control point has no heading).
    private Pose start;
    private final Pose shootSpot = poseFactory.of(58, 15, 90);
    private final Pose somth = poseFactory.of(52, 114.5, 90);
    private Pose point1;
    private Pose point2;
    private Pose point2Control1;

    private Pose point3;
    private Pose point3Control1;
    private Pose point3Control2;

    private Pose point4;
    private Pose point4Control1;
    private Pose point4Control2;
    private Pose point5;

    private Pose point6;
    private Pose park;

    /**
     * The shots of this autonomous, in the order they are taken. Each has its own flywheel
     * RPM and P in {@link RobotConstants.TurretAuto2Points}; they are read every loop, so an
     * edit in Panels applies right away.
     */
    private enum ShotSpot {
        /** Shot 1, at the start pose. */
        START,
        /** Shot 2, the first shot at point 3. */
        POINT3,
        /** Shot 3, the second shot at point 3, after the point 4 and 5 pickup. */
        POINT3_SECOND,
        /** Shot 4, at point 6. */
        POINT6;

        double rpm() {
            switch (this) {
                case START:
                    return RobotConstants.TurretAuto2Points.START_SHOT_RPM;
                case POINT3:
                    return RobotConstants.TurretAuto2Points.POINT3_SHOT_RPM;
                case POINT3_SECOND:
                    return RobotConstants.TurretAuto2Points.POINT3_SECOND_SHOT_RPM;
                default:
                    return RobotConstants.TurretAuto2Points.POINT6_SHOT_RPM;
            }
        }

        double p() {
            switch (this) {
                case START:
                    return RobotConstants.TurretAuto2Points.START_SHOT_P;
                case POINT3:
                    return RobotConstants.TurretAuto2Points.POINT3_SHOT_P;
                case POINT3_SECOND:
                    return RobotConstants.TurretAuto2Points.POINT3_SECOND_SHOT_P;
                default:
                    return RobotConstants.TurretAuto2Points.POINT6_SHOT_P;
            }
        }
    }

    /** The shot the flywheels are set for: the one being taken, or else the next one. */
    private ShotSpot nextShot = ShotSpot.START;

    // The start pose last given to the follower, so an edit of it can be detected.
    private boolean startApplied = false;
    private double appliedStartX;
    private double appliedStartY;
    private double appliedStartHeadingDeg;

    /** Rebuilds every point from the live values in {@link RobotConstants.TurretAuto2Points}. */
    private void refreshPoints() {
        start = poseFactory.of(
                RobotConstants.TurretAuto2Points.START_X,
                RobotConstants.TurretAuto2Points.START_Y,
                RobotConstants.TurretAuto2Points.START_HEADING_DEG);
        point1 = poseFactory.of(
                RobotConstants.TurretAuto2Points.POINT1_X,
                RobotConstants.TurretAuto2Points.POINT1_Y,
                RobotConstants.TurretAuto2Points.POINT1_HEADING_DEG);
        point2 = poseFactory.of(
                RobotConstants.TurretAuto2Points.POINT2_X,
                RobotConstants.TurretAuto2Points.POINT2_Y,
                RobotConstants.TurretAuto2Points.POINT2_HEADING_DEG);
        point2Control1 = poseFactory.of(
                RobotConstants.TurretAuto2Points.POINT2_CONTROL1_X,
                RobotConstants.TurretAuto2Points.POINT2_CONTROL1_Y, 0);
        point3 = poseFactory.of(
                RobotConstants.TurretAuto2Points.POINT3_X,
                RobotConstants.TurretAuto2Points.POINT3_Y,
                RobotConstants.TurretAuto2Points.POINT3_HEADING_DEG);
        point3Control1 = poseFactory.of(
                RobotConstants.TurretAuto2Points.POINT3_CONTROL1_X,
                RobotConstants.TurretAuto2Points.POINT3_CONTROL1_Y, 0);
        point3Control2 = poseFactory.of(
                RobotConstants.TurretAuto2Points.POINT3_CONTROL2_X,
                RobotConstants.TurretAuto2Points.POINT3_CONTROL2_Y, 0);
        point4 = poseFactory.of(
                RobotConstants.TurretAuto2Points.POINT4_X,
                RobotConstants.TurretAuto2Points.POINT4_Y,
                RobotConstants.TurretAuto2Points.POINT4_HEADING_DEG);
        point4Control1 = poseFactory.of(
                RobotConstants.TurretAuto2Points.POINT4_CONTROL1_X,
                RobotConstants.TurretAuto2Points.POINT4_CONTROL1_Y, 0);
        point4Control2 = poseFactory.of(
                RobotConstants.TurretAuto2Points.POINT4_CONTROL2_X,
                RobotConstants.TurretAuto2Points.POINT4_CONTROL2_Y, 0);
        point5 = poseFactory.of(
                RobotConstants.TurretAuto2Points.POINT5_X,
                RobotConstants.TurretAuto2Points.POINT5_Y,
                RobotConstants.TurretAuto2Points.POINT5_HEADING_DEG);
        point6 = poseFactory.of(
                RobotConstants.TurretAuto2Points.POINT6_X,
                RobotConstants.TurretAuto2Points.POINT6_Y,
                RobotConstants.TurretAuto2Points.POINT6_HEADING_DEG);
        park = poseFactory.of(
                RobotConstants.TurretAuto2Points.PARK_X,
                RobotConstants.TurretAuto2Points.PARK_Y,
                RobotConstants.TurretAuto2Points.PARK_HEADING_DEG);
    }

    /**
     * Re-reads the points from Panels and, the first time and whenever the START values
     * were edited, gives the follower (and the TeleOp hand-off) the new start pose. The
     * follower is only touched when the start changed, not on every loop.
     */
    private void syncStartPose() {
        refreshPoints();
        if (!startApplied
                || RobotConstants.TurretAuto2Points.START_X != appliedStartX
                || RobotConstants.TurretAuto2Points.START_Y != appliedStartY
                || RobotConstants.TurretAuto2Points.START_HEADING_DEG != appliedStartHeadingDeg) {
            follower.setPose(start);
            follower.update();
            // Hand-off to TeleOp starts at the auto start pose, in case auto is
            // stopped before it ever moves.
            blackboard.put(RobotBlackboard.LAST_AUTO_POSE, start);
            appliedStartX = RobotConstants.TurretAuto2Points.START_X;
            appliedStartY = RobotConstants.TurretAuto2Points.START_Y;
            appliedStartHeadingDeg = RobotConstants.TurretAuto2Points.START_HEADING_DEG;
            startApplied = true;
        }
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                // Shot 1, at the start: START_SHOT_RPM and START_SHOT_P (see setShooterTarget).
                shootBalls(),
                // The flywheels go to the point 3 speed now, on the way there.
                nextShotAt(ShotSpot.POINT3),
                runIntakeAndTransfer(),
                follow(follower, Paths.line(shootSpot, point1).linear(shootSpot, point1)),
                follow(follower, Paths.line(point1, point2).constant(point2)
                        .with(Constants.foresightConfig.maxPathSpeed.at(Range.clip(
                                RobotConstants.TurretAuto2Points.POINT2_SPEED, 0.1, 1.0)))),
                waitMs(750),
                stopIntakeAndTransfer(),
                follow(follower, Paths.curve(point2,point3Control1,point3Control2, point3).linear(point2, point3)),
                // Shot 2, at point 3: POINT3_SHOT_RPM and POINT3_SHOT_P.
                shootBalls(),
                nextShotAt(ShotSpot.POINT3_SECOND),
                follow(follower, Paths.curve(point3, point4Control1, point4Control2, point4).linear(point3, point4)),
                flowerPositionD(),
                runIntakeAndTransfer(),
                waitMs(750),
                follow(follower, Paths.line(point4, point5).linear(point4, point5)),
                waitMs(1500),
                follow(follower, Paths.line(point5, point4).linear(point5, point4)),
                stopIntakeAndTransfer(),
                waitMs(200),
                flowerPositionA(),
                // Same curve driven backwards, so the control points are in reverse order.
                follow(follower, Paths.curve(point4, point4Control2, point4Control1, point3).linear(point4, point3)),
                // Shot 3, at point 3 again: POINT3_SECOND_SHOT_RPM and POINT3_SECOND_SHOT_P.
                shootBalls(),
                nextShotAt(ShotSpot.POINT6),
                // The turret is off until here; from here on it tracks the hive.
                turretOn(),
                flowerPositionD(),
                follow(follower, Paths.line(point3, somth).linear(point3, somth)),
                runIntakeAndTransfer(),
                follow(follower, Paths.line(somth, point6).linear(somth, point6)),
                waitMs(1000),
                stopIntakeAndTransfer(),
                waitMs(200),
                // Shot 4, at point 6: POINT6_SHOT_RPM and POINT6_SHOT_P.
                shootBalls(),
                follow(follower, Paths.line(point6, park).linear(point6, park)),
                turretStraightAhead()
        );
    }

    /**
     * Picks the shot the flywheels are set for from this step of {@link #autoRoutine()} on.
     * Put it right after a shot, so the flywheels reach the next shot's speed while the
     * robot drives there.
     */
    private Command nextShotAt(ShotSpot spot) {
        return instant(() -> nextShot = spot);
    }

    /** Moves the flower servo to position A. */
    public Command flowerPositionA() {
        return instant(() -> flowerServo.setPosition(RobotConstants.FlowerRamp.POSITION_A));
    }

    public Command flowerPositionC() {
        return instant(() -> flowerServo.setPosition(RobotConstants.FlowerRamp.POSITION_C));
    }

    /** Moves the flower servo to position B. */
    public Command flowerPositionB() {
        return instant(() -> flowerServo.setPosition(RobotConstants.FlowerRamp.POSITION_B));
    }

    /** Moves the flower servo to position B. */
    public Command flowerPositionD() {
        return instant(() -> flowerServo.setPosition(RobotConstants.FlowerRamp.POSITION_D));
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

    /**
     * Shoots the balls currently held by the robot, at the RPM and P of the shot picked with
     * {@link #nextShotAt(ShotSpot)} (shot 1 at Play):
     * <ol>
     *   <li>ends the turret's start-angle hold,</li>
     *   <li>waits until both flywheels are at speed, at most
     *       {@link RobotConstants.Auto#SPIN_UP_TIMEOUT_MS},</li>
     *   <li>waits until the turret is aimed (only once it is switched on), at most
     *       {@link RobotConstants.Turret#AIM_WAIT_TIMEOUT_MS},</li>
     *   <li>opens the gate and waits for the servo to move,</li>
     *   <li>runs the intake and transfer inward for
     *       {@link RobotConstants.Auto#FEED_TIME_MS} to feed the balls,</li>
     *   <li>stops the intake and transfer and closes the gate. The flywheels run from Play
     *       until the auto ends.</li>
     * </ol>
     *
     * <p>The robot does not drive while this runs.
     */
    public Command shootBalls() {
        return sequential(
                instant(() -> {
                    // The turret may be held at its start angle; from the first shot it tracks the hive.
                    if (turret != null) {
                        turret.releaseStartAngle();
                    }
                    setShooterTarget();
                }),
                race(
                        waitUntil(() -> outtake.atSpeed()),
                        waitMs(RobotConstants.Auto.SPIN_UP_TIMEOUT_MS)
                ),
                // Do not fire while the turret is still swinging to the hive.
                race(
                        waitUntil(() -> turretReadyToShoot()),
                        waitMs(RobotConstants.Turret.AIM_WAIT_TIMEOUT_MS)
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

    /**
     * Sets the flywheels to the RPM and P of the shot being taken, or of the next one while
     * driving to it. Called every loop, so a value edited in Panels applies right away.
     */
    private void setShooterTarget() {
        outtake.outtakeAt(nextShot.rpm(), nextShot.p());
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        intake = new IntakeSubsystem(hardwareMap);
        outtake = new OuttakeSubsystem(hardwareMap);
        flowerServo = hardwareMap.get(Servo.class, RobotConstants.FlowerRamp.NAME);
        flowerServo.setPosition(RobotConstants.FlowerRamp.POSITION_A);
        follower = Constants.create(hardwareMap);
        // Builds the points from Panels and gives the follower the start pose (and records
        // it as the TeleOp hand-off pose in case auto is stopped before it ever moves).
        syncStartPose();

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
            flowerServo.setPosition(RobotConstants.FlowerRamp.POSITION_A);

            telemetry.addLine("TurretAuto2 ready");
            telemetry.addLine("Path points and shot RPMs: edit them in Panels"
                    + " (RobotConstants > TurretAuto2Points) before Play.");
            telemetry.addData("Shot RPM start / point 3 / point 3 again / point 6",
                    "%.0f / %.0f / %.0f / %.0f",
                    ShotSpot.START.rpm(), ShotSpot.POINT3.rpm(),
                    ShotSpot.POINT3_SECOND.rpm(), ShotSpot.POINT6.rpm());
            telemetry.addData("Start X / Y / Heading", "%.1f in / %.1f in / %.1f deg",
                    RobotConstants.TurretAuto2Points.START_X,
                    RobotConstants.TurretAuto2Points.START_Y,
                    RobotConstants.TurretAuto2Points.START_HEADING_DEG);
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
                // Flywheels hold the RPM of the shot being taken, or of the next one.
                setShooterTarget();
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
            telemetry.addData("Shooter", "set for shot %s: %.0f RPM, P %.5f",
                    nextShot, nextShot.rpm(), nextShot.p());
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
        flowerServo.setPosition(RobotConstants.FlowerRamp.POSITION_A);
        if (turret != null) {
            turret.stop();
        }
    }
}
