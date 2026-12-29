package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Curve;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.utils.Angle;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.RobotConstants.ThreeTipHRConfig;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.misc.FieldDrawing;
import org.firstinspires.ftc.teamcode.misc.RobotBlackboard;

/**
 * 3TIP_HR: {@link Auto2TipTurret} with a new path. The mechanisms and waits are the same; the
 * differences are the start position, one curve from the top flower to the left flower, and
 * after the left flower a shot at the BOTTOM_ANGLE_SHOOT place, a pick-up along the left wall,
 * a second shot from the same place and a park.
 *
 * <p>All points, shot values and waits are in {@link ThreeTipHRConfig} (Panels).
 *
 * <p>Shots at points 3, 8 and 10: the gate opens shortly before the path to the point ends
 * ({@link #followOpeningGate}), and on arrival the intake and transfer feed the balls
 * ({@link #feedBalls()}). The first shot has no path before it ({@link #shootAtStart()}).
 *
 * <p>Order: shoot at the start, curve to point 1 and into the corner (point 2), shoot at point 3
 * (the TOP_ANGLE_SHOOT place), ramp down and intake to points 4 and 5, feed through the open
 * gate at point 5, curve to point 6 (ramp down, intake), into the wall at point 7, shoot at
 * point 8, intake up the left wall to point 9, shoot at point 10, park at point 11.
 */
@Autonomous(name = "3TIP_HR", group = "Autonomous",
        preselectTeleOp = RobotConstants.OpModeNames.TELEOP_AFTER_AUTO)
public class Auto_3TIP_HR extends LinearOpMode {

    /**
     * True aims the turret at the hive during the autonomous. Point it straight forward
     * before Play: that is where its zero is taken.
     */
    private static final boolean TURRET_ENABLED = true;

    /** The shot spots of this auto. Each has its own flywheel RPM and P in Panels. */
    private enum ShotSpot {
        START, POINT3, POINT5, POINT8, POINT10;

        double rpm() {
            switch (this) {
                case START: return ThreeTipHRConfig.FIRST_SHOT_RPM;
                case POINT3: return ThreeTipHRConfig.POINT3_SHOT_RPM;
                case POINT5: return ThreeTipHRConfig.POINT5_SHOT_RPM;
                case POINT8: return ThreeTipHRConfig.POINT8_SHOT_RPM;
                default: return ThreeTipHRConfig.POINT10_SHOT_RPM;
            }
        }

        double p() {
            switch (this) {
                case START: return ThreeTipHRConfig.FIRST_SHOT_P;
                case POINT3: return ThreeTipHRConfig.POINT3_SHOT_P;
                case POINT5: return ThreeTipHRConfig.POINT5_SHOT_P;
                case POINT8: return ThreeTipHRConfig.POINT8_SHOT_P;
                default: return ThreeTipHRConfig.POINT10_SHOT_P;
            }
        }
    }

    /**
     * The next shot spot. The flywheels run at its RPM and P from Play on; it moves to the
     * next spot right after each shot, so they spin up on the drive there.
     */
    private ShotSpot nextShot = ShotSpot.START;

    private Follower follower;
    private IntakeSubsystem intake;
    private OuttakeSubsystem outtake;
    private TurretSubsystem turret;
    private Servo flowerServo;

    /** When the gate opened ahead of a shot point (System.nanoTime), 0 if it did not. */
    private long gateOpenedEarlyNanos = 0;
    /** For telemetry: how long before arrival the gate opened at the last shot point. */
    private double lastGateLeadMs = 0.0;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // The path points. They come from ThreeTipHRConfig (editable in Panels) and are rebuilt by
    // refreshPoints() while waiting for Play and when Play is pressed, so they are not final.
    // Control points only use X and Y (a Bezier control point has no heading).
    private Pose start;
    private Pose point1;
    private Pose point1Control1;
    private Pose point2;
    private Pose point3;
    private Pose point3Control1;
    private Pose point4;
    private Pose point4Control1;
    private Pose point5;
    private Pose point6;
    private Pose point6Control1;
    private Pose point6Control2;
    private Pose point7;
    private Pose point8;
    private Pose point8Control1;
    private Pose point9;
    private Pose point9Control1;
    private Pose point10;
    private Pose point11;

    // The start pose last given to the follower, so an edit of it can be detected.
    private boolean startApplied = false;
    private double appliedStartX;
    private double appliedStartY;
    private double appliedStartHeadingDeg;

    /** Rebuilds every point from the live values in {@link ThreeTipHRConfig}. */
    private void refreshPoints() {
        start = poseFactory.of(ThreeTipHRConfig.START_X, ThreeTipHRConfig.START_Y, ThreeTipHRConfig.START_HEADING_DEG);
        point1 = poseFactory.of(ThreeTipHRConfig.POINT1_X, ThreeTipHRConfig.POINT1_Y, ThreeTipHRConfig.POINT1_HEADING_DEG);
        point1Control1 = poseFactory.of(ThreeTipHRConfig.POINT1_CONTROL1_X, ThreeTipHRConfig.POINT1_CONTROL1_Y, 0);
        point2 = poseFactory.of(ThreeTipHRConfig.POINT2_X, ThreeTipHRConfig.POINT2_Y, ThreeTipHRConfig.POINT2_HEADING_DEG);
        point3 = poseFactory.of(ThreeTipHRConfig.POINT3_X, ThreeTipHRConfig.POINT3_Y, ThreeTipHRConfig.POINT3_HEADING_DEG);
        point3Control1 = poseFactory.of(ThreeTipHRConfig.POINT3_CONTROL1_X, ThreeTipHRConfig.POINT3_CONTROL1_Y, 0);
        point4 = poseFactory.of(ThreeTipHRConfig.POINT4_X, ThreeTipHRConfig.POINT4_Y, ThreeTipHRConfig.POINT4_HEADING_DEG);
        point4Control1 = poseFactory.of(ThreeTipHRConfig.POINT4_CONTROL1_X, ThreeTipHRConfig.POINT4_CONTROL1_Y, 0);
        point5 = poseFactory.of(ThreeTipHRConfig.POINT5_X, ThreeTipHRConfig.POINT5_Y, ThreeTipHRConfig.POINT5_HEADING_DEG);
        point6 = poseFactory.of(ThreeTipHRConfig.POINT6_X, ThreeTipHRConfig.POINT6_Y, ThreeTipHRConfig.POINT6_HEADING_DEG);
        point6Control1 = poseFactory.of(ThreeTipHRConfig.POINT6_CONTROL1_X, ThreeTipHRConfig.POINT6_CONTROL1_Y, 0);
        point6Control2 = poseFactory.of(ThreeTipHRConfig.POINT6_CONTROL2_X, ThreeTipHRConfig.POINT6_CONTROL2_Y, 0);
        point7 = poseFactory.of(ThreeTipHRConfig.POINT7_X, ThreeTipHRConfig.POINT7_Y, ThreeTipHRConfig.POINT7_HEADING_DEG);
        point8 = poseFactory.of(ThreeTipHRConfig.POINT8_X, ThreeTipHRConfig.POINT8_Y, ThreeTipHRConfig.POINT8_HEADING_DEG);
        point8Control1 = poseFactory.of(ThreeTipHRConfig.POINT8_CONTROL1_X, ThreeTipHRConfig.POINT8_CONTROL1_Y, 0);
        point9 = poseFactory.of(ThreeTipHRConfig.POINT9_X, ThreeTipHRConfig.POINT9_Y, ThreeTipHRConfig.POINT9_HEADING_DEG);
        point9Control1 = poseFactory.of(ThreeTipHRConfig.POINT9_CONTROL1_X, ThreeTipHRConfig.POINT9_CONTROL1_Y, 0);
        point10 = poseFactory.of(ThreeTipHRConfig.POINT10_X, ThreeTipHRConfig.POINT10_Y, ThreeTipHRConfig.POINT10_HEADING_DEG);
        point11 = poseFactory.of(ThreeTipHRConfig.POINT11_X, ThreeTipHRConfig.POINT11_Y, ThreeTipHRConfig.POINT11_HEADING_DEG);
    }

    /**
     * Re-reads the points from Panels and, the first time and whenever the START values were
     * edited, gives the follower (and the TeleOp hand-off) the new start pose. The follower is
     * only touched when the start changed, not on every loop.
     */
    private void syncStartPose() {
        refreshPoints();
        if (!startApplied
                || ThreeTipHRConfig.START_X != appliedStartX
                || ThreeTipHRConfig.START_Y != appliedStartY
                || ThreeTipHRConfig.START_HEADING_DEG != appliedStartHeadingDeg) {
            follower.setPose(start);
            follower.update();
            // Hand-off to TeleOp starts at the auto start pose, in case auto is
            // stopped before it ever moves.
            blackboard.put(RobotBlackboard.LAST_AUTO_POSE, start);
            appliedStartX = ThreeTipHRConfig.START_X;
            appliedStartY = ThreeTipHRConfig.START_Y;
            appliedStartHeadingDeg = ThreeTipHRConfig.START_HEADING_DEG;
            startApplied = true;
        }
    }

    // Autonomous routine. The ramp is down only while collecting at a flower.
    public Command autoRoutine() {
        return sequential(
                // First shot from the start position. The robot does not face the hive there
                // (it is left of it, heading 90), so the turret aims this shot.
                turretTrackHive(),
                shootAtStart(),
                nextShotAt(ShotSpot.POINT3),
                runIntakeAndTransfer(),
                // Curve to point 1, then into the corner (point 2) to pick those balls.
                follow(follower, path1()),
                follow(follower, path2()),
                waitMs(ThreeTipHRConfig.WAIT_AFTER_INTAKE_START_MS),
                // To point 3 (the TOP_ANGLE_SHOOT place). The gate opens just before the path
                // ends and the balls are fed on arrival.
                stopIntakeAndTransfer(),
                followOpeningGate(path3()),
                feedBalls(),
                nextShotAt(ShotSpot.POINT5),
                // Top flower: ramp down, intake and transfer running, to point 4, then point 5.
                parallel(
                        flowerDown(),
                        runIntakeAndTransfer()
                ),
                follow(follower, path4()),
                instant(() -> outtake.setGateOpen(true)),
                runIntakeAndTransfer(),
                follow(follower, path5()),
                // At point 5: open the gate and run the intake and transfer to feed the balls.
                // Hold the turret still while the rest of the balls leave.
                instant(() -> setTurretShotFreeze(true)),
                waitMs(ThreeTipHRConfig.POINT5_FEED_TIME_MS),
                stopIntakeAndTransfer(),
                instant(() -> {
                    outtake.setGateOpen(false);
                    setTurretShotFreeze(false);
                }),
                nextShotAt(ShotSpot.POINT8),
                // One curve from the top flower to the left flower (point 6). The ramp goes up
                // once the robot has backed away from the top flower.
                parallel(
                        follow(follower, path6()),
                        sequential(waitMs(ThreeTipHRConfig.FLOWER_UP_DELAY_MS), flowerUp())
                ),
                // At point 6 the ramp goes down and the intake runs.
                flowerDown(),
                runIntakeAndTransfer(),
                // Into the wall (point 7) and wait there.
                follow(follower, path7()),
                waitMs(ThreeTipHRConfig.WAIT_AT_WALL_MS),
                // To point 8 (the BOTTOM_ANGLE_SHOOT place) and shoot. The ramp goes up once
                // the robot has backed away from the left flower. The gate opens just before
                // the path ends (the intake and transfer stop then) and the balls are fed on
                // arrival.
                parallel(
                        followOpeningGate(path8()),
                        sequential(waitMs(ThreeTipHRConfig.FLOWER_UP_DELAY_MS), flowerUp())
                ),
                feedBalls(),
                nextShotAt(ShotSpot.POINT10),
                // Intake up the left wall to point 9, wait there, then back to shoot.
                runIntakeAndTransfer(),
                follow(follower, path9()),
                waitMs(ThreeTipHRConfig.WAIT_AT_POINT9_MS),
                followOpeningGate(path10()),
                feedBalls(),
                // Park.
                follow(follower, path11())
        );
    }

    /** Moves the flower ramp up (FLOWER_UP, the one used for shooting). */
    public Command flowerUp() {
        return instant(() -> flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP));
    }

    /** Moves the flower ramp down (the collecting position). */
    public Command flowerDown() {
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
     * Turns the turret off: it stops tracking and its servos get zero power (DISABLED mode)
     * until {@link #turretTrackHive()}. The shot is then aimed by the robot's heading alone.
     */
    public Command turretOff() {
        return instant(() -> {
            if (turret != null) {
                turret.setMode(TurretSubsystem.TurretMode.DISABLED);
            }
        });
    }

    /** Holds the turret still during a shot (see {@link TurretSubsystem#setShotFreeze}). */
    private void setTurretShotFreeze(boolean freeze) {
        if (turret != null) {
            turret.setShotFreeze(freeze);
        }
    }

    /** Makes the turret track the hive (again, after {@link #turretOff()}). */
    public Command turretTrackHive() {
        return instant(() -> {
            if (turret != null) {
                turret.setMode(TurretSubsystem.TurretMode.TRACKING);
            }
        });
    }

    /**
     * The first shot, from the start position (there is no path before it): freezes the
     * turret, opens the gate, waits {@link ThreeTipHRConfig#FIRST_SHOT_GATE_OPEN_WAIT_MS},
     * then feeds the balls ({@link #feedBalls()}).
     */
    public Command shootAtStart() {
        return sequential(
                instant(() -> {
                    setTurretShotFreeze(true);
                    outtake.setGateOpen(true);
                }),
                waitMs(ThreeTipHRConfig.FIRST_SHOT_GATE_OPEN_WAIT_MS),
                feedBalls()
        );
    }

    /**
     * Follows a path that ends at a shot point. About
     * {@link ThreeTipHRConfig#SHOOT_GATE_OPEN_BEFORE_END_MS} before the path ends, the intake
     * and transfer stop and the gate opens. Put {@link #feedBalls()} right after it.
     *
     * <p>The turret is not frozen here: the robot is still moving, so it keeps tracking.
     * If the estimate never says "close enough", the gate opens in {@link #feedBalls()}.
     */
    private Command followOpeningGate(Path path) {
        return deadline(
                follow(follower, path),
                sequential(
                        waitUntil(() -> msToPathEnd(follower, path, pathEndParameter())
                                <= ThreeTipHRConfig.SHOOT_GATE_OPEN_BEFORE_END_MS),
                        instant(() -> {
                            intake.stopIntake();
                            intake.stopTransfer();
                            outtake.setGateOpen(true);
                            gateOpenedEarlyNanos = System.nanoTime();
                        })
                )
        );
    }

    /**
     * Feeds the balls at a shot point, without waiting for the flywheels or the turret:
     * freezes the turret where it is, makes sure the gate is open, runs the intake and
     * transfer for {@link ThreeTipHRConfig#SHOOT_FEED_TIME_MS}, then stops them, closes the
     * gate and lets the turret move again. The flywheels keep running at the next shot's
     * RPM (see the loop in {@link #runOpMode()}).
     */
    public Command feedBalls() {
        return sequential(
                instant(() -> {
                    lastGateLeadMs = gateOpenedEarlyNanos == 0
                            ? 0.0
                            : (System.nanoTime() - gateOpenedEarlyNanos) / 1.0e6;
                    gateOpenedEarlyNanos = 0;
                    setTurretShotFreeze(true);
                    outtake.setGateOpen(true);
                    intake.intake();
                    intake.transfer();
                }),
                waitMs(ThreeTipHRConfig.SHOOT_FEED_TIME_MS),
                instant(() -> {
                    intake.stopIntake();
                    intake.stopTransfer();
                    outtake.setGateOpen(false);
                    setTurretShotFreeze(false);
                })
        );
    }

    /**
     * @return the path parameter (0 to 1) at which Pedro counts a path as finished. It is
     *         slightly before the end point (Foresight's parametricTConstraint).
     */
    private static double pathEndParameter() {
        return 1.0 - Constants.foresightConfig.parametricTConstraint.get();
    }

    /**
     * Estimates how long it is until the follow command of a path finishes, which is when the
     * robot passes the path parameter {@code endParameter}.
     *
     * <p>It takes the robot to be braking evenly to a stop at the end point, which is the
     * speed profile Foresight aims for. Before the braking starts the estimate is too long,
     * so the gate cannot open early because of it.
     *
     * @param follower     the follower that is following {@code path}
     * @param path         the path being followed
     * @param endParameter path parameter (0 to 1) at which the follow command finishes
     * @return estimated time in milliseconds, 0 when that place is reached, infinity while
     *         the robot stands still
     */
    static double msToPathEnd(Follower follower, Path path, double endParameter) {
        double inchesLeft = path.curve.remainingDistance(follower.parametricCompletion());
        double inchesLeftAtFinish = path.curve.remainingDistance(endParameter);
        if (inchesLeft <= inchesLeftAtFinish) {
            return 0.0;
        }
        double speed = follower.velocity().linSpeed();
        if (speed < 1.0e-3) {
            return Double.POSITIVE_INFINITY;
        }
        // Even braking from "speed" to zero over "inchesLeft" takes 2 * inchesLeft / speed
        // seconds; the part of it up to "inchesLeftAtFinish" is the factor behind it.
        return 2000.0 * inchesLeft / speed * (1.0 - Math.sqrt(inchesLeftAtFinish / inchesLeft));
    }

    /** Switches the flywheels to the RPM and P of the given shot spot. */
    private Command nextShotAt(ShotSpot spot) {
        return instant(() -> nextShot = spot);
    }

    /**
     * Sets the flywheels to the RPM and P of the next shot spot (see {@link ShotSpot}).
     * The values are read every loop, so a Panels edit takes effect right away.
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
        flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP);
        follower = Constants.create(hardwareMap);
        // Builds the points from Panels and gives the follower the start pose (and records it
        // as the TeleOp hand-off pose in case auto is stopped before it ever moves).
        syncStartPose();

        // Turret: built AFTER the follower, because its encoder is read through a
        // drive motor port (Turret.ENCODER_PORT). It tracks the hive from Play on.
        if (TURRET_ENABLED) {
            turret = new TurretSubsystem(hardwareMap);
            turret.setMode(TurretSubsystem.TurretMode.TRACKING);
        }

        // While waiting for Play, keep declaring "where the turret points now" as
        // straight forward, so the zero is the one at the moment Play is pressed.
        // TeleOp restores this zero, so it knows where the turret points after autonomous.
        while (opModeInInit()) {
            int turretZeroTicks;
            if (turret != null) {
                turret.resetAngle();
                turretZeroTicks = turret.getZeroOffsetTicks();
            } else {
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
            flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP);

            telemetry.addLine("3TIP_HR ready");
            telemetry.addData("Start X / Y / Heading", "%.1f in / %.1f in / %.1f deg",
                    ThreeTipHRConfig.START_X, ThreeTipHRConfig.START_Y,
                    ThreeTipHRConfig.START_HEADING_DEG);
            telemetry.addLine("Path points and values: edit them in Panels (RobotConstants.ThreeTipHRConfig) before Play.");
            if (turret == null) {
                telemetry.addLine("Turret: DISABLED in this auto (TURRET_ENABLED = false)");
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
        // Turn the turret to its start angle and hold it until the first shot.
        if (turret != null) {
            turret.holdStartAngle();
        }
        // Final read of the Panels values: every path below is built from them right now.
        syncStartPose();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            FieldDrawing.draw(follower.pose(), turret);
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
                // Flywheels run at the next shot's RPM throughout the auto, so they are
                // already near speed when the next shot starts.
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
            telemetry.addData("Next shot", "%s: %.0f RPM, P %.4f",
                    nextShot, nextShot.rpm(), nextShot.p());
            telemetry.addData("Outtake RPM (L/R)", "%.0f / %.0f (atSpeed=%b)",
                    outtake.getLeftRpm(), outtake.getRightRpm(), outtake.atSpeed());
            telemetry.addData("Outtake Gate", outtake.isGateOpen() ? "OPEN" : "CLOSED");
            telemetry.addData("Gate opened before arrival (last shot)", "%.0f ms (wanted %.0f)",
                    lastGateLeadMs, ThreeTipHRConfig.SHOOT_GATE_OPEN_BEFORE_END_MS);
            telemetry.addData("Flower servo command", "%.2f", flowerServo.getPosition());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        follower.stop();
        outtake.stop();
        flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP);
        if (turret != null) {
            turret.stop();
        }
    }

    /**
     * Sets the heading of a long leg for speed. A mecanum drive is fastest when the robot is
     * lined up with its direction of travel and slowest at an angle, so the robot turns to the
     * direction of travel over the first part of the path, stays lined up with the path through
     * the middle, and turns to the end heading over the last part.
     *
     * <p>With {@link ThreeTipHRConfig#FAST_HEADINGS} false this is the old behavior: an even
     * turn from the start heading to the end heading over the whole path.
     *
     * @param path      the path, without a heading yet
     * @param from      pose at the start of the path (its heading is used)
     * @param to        pose at the end of the path (its heading is used)
     * @param tailFirst true drives with the back of the robot leading, false with the intake leading
     */
    private Path fastLeg(Path path, Pose from, Pose to, boolean tailFirst) {
        if (!ThreeTipHRConfig.FAST_HEADINGS) {
            return path.linear(from, to);
        }
        double turnIn = Range.clip(ThreeTipHRConfig.FAST_TURN_IN_FRACTION, 0.02, 0.45);
        double turnOut = Range.clip(ThreeTipHRConfig.FAST_TURN_OUT_FRACTION, 0.02, 0.45);
        Curve curve = path.curve;
        // Tail first is not written as Interpolator.tangent.reverse(): inside a piecewise heading
        // Pedro 3.0.2 reads that one at the wrong place along a curved path (reverse() drops the
        // "geometric" mark), which leaves the robot a few degrees off the path direction.
        Interpolator along = tailFirst
                ? Interpolator.geometric((c, t) -> Angle.normalize(c.tangent(t).theta() + Math.PI))
                : Interpolator.tangent;
        // The heading of "lined up with the path" where the two turns meet it, so the heading
        // does not jump there.
        double alongAfterTurnIn = along.interpolate(curve, curve.parameter(turnIn));
        double alongBeforeTurnOut = along.interpolate(curve, curve.parameter(1.0 - turnOut));
        return path.heading(Interpolator.piecewise()
                .until(turnIn, Interpolator.linear(from.heading(), alongAfterTurnIn))
                .until(1.0 - turnOut, along)
                .until(1.0, Interpolator.linear(alongBeforeTurnOut, to.heading())));
    }

    public Path path1() {
        return Paths.curve(start, point1Control1, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).linear(point1, point2);
    }

    public Path path3() {
        // Tail first: the robot leaves the corner backwards.
        return fastLeg(Paths.curve(point2, point3Control1, point3), point2, point3, true);
    }

    public Path path4() {
        return Paths.curve(point3, point4Control1, point4).linear(point3, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).linear(point4, point5);
    }

    public Path path6() {
        return Paths.curve(point5, point6Control1, point6Control2, point6).linear(point5, point6);
    }

    public Path path7() {
        return Paths.line(point6, point7).linear(point6, point7);
    }

    public Path path8() {
        return Paths.curve(point7, point8Control1, point8).linear(point7, point8);
    }

    public Path path9() {
        // Nose first: the intake leads up the wall.
        return fastLeg(Paths.curve(point8, point9Control1, point9), point8, point9, false);
    }

    public Path path10() {
        // Tail first, back to the shooting place.
        return fastLeg(Paths.line(point9, point10), point9, point10, true);
    }

    public Path path11() {
        // Nose first to the park spot.
        return fastLeg(Paths.line(point10, point11), point10, point11, false);
    }
}
