package org.firstinspires.ftc.teamcode;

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

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * 2_TIP_TURRET_AUTO: the turret aims at the hive for the whole auto and every shot waits for
 * the flywheels to be at speed (and the turret on target). The exceptions are the first shot
 * and the shot at point 3: the turret is turned off (zero power) for those, and goes back to
 * tracking the hive after the point 3 shot.
 *
 * <p>All points and waits are in {@link RobotConstants.Auto2TipTurretConfig} (Panels).
 *
 * <p>Order: shoot at the start, curve to point 1 and into the corner (point 2), shoot at point 3
 * (the TOP_ANGLE_SHOOT spot) with the turret off,
 * ramp down and intake to points 4 and 5, feed through the open gate at point 5, back to point 6, curve to point 7 (ramp down,
 * intake), into the wall at point 8 and back to point 9, then shoot at point 10 with the ramp
 * down.
 */
@Autonomous(name = "2_TIP_TURRET_AUTO", group = "Autonomous",
        preselectTeleOp = RobotConstants.OpModeNames.TELEOP_AFTER_AUTO)
public class Auto2TipTurret extends LinearOpMode {

    /**
     * True aims the turret at the hive for the whole autonomous. Point it straight forward
     * before Play: that is where its zero is taken.
     */
    private static final boolean TURRET_ENABLED = true;

    /** The shot spots of this auto. Each has its own flywheel RPM and P in Panels. */
    private enum ShotSpot {
        START, POINT3, POINT5, POINT10;

        double rpm() {
            switch (this) {
                case START: return RobotConstants.Auto2TipTurretConfig.FIRST_SHOT_RPM;
                case POINT3: return RobotConstants.Auto2TipTurretConfig.POINT3_SHOT_RPM;
                case POINT5: return RobotConstants.Auto2TipTurretConfig.POINT5_SHOT_RPM;
                default: return RobotConstants.Auto2TipTurretConfig.POINT10_SHOT_RPM;
            }
        }

        double p() {
            switch (this) {
                case START: return RobotConstants.Auto2TipTurretConfig.FIRST_SHOT_P;
                case POINT3: return RobotConstants.Auto2TipTurretConfig.POINT3_SHOT_P;
                case POINT5: return RobotConstants.Auto2TipTurretConfig.POINT5_SHOT_P;
                default: return RobotConstants.Auto2TipTurretConfig.POINT10_SHOT_P;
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

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // The path points. They come from RobotConstants.Auto2TipTurretConfig (editable in Panels) and are rebuilt
    // by refreshPoints() while waiting for Play and when Play is pressed, so they are not final.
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
    private Pose point7;
    private Pose point7Control1;
    private Pose point8;
    private Pose point9;
    private Pose point10;
    private Pose point10Control1;

    // The start pose last given to the follower, so an edit of it can be detected.
    private boolean startApplied = false;
    private double appliedStartX;
    private double appliedStartY;
    private double appliedStartHeadingDeg;

    /** Rebuilds every point from the live values in {@link RobotConstants.Auto2TipTurretConfig}. */
    private void refreshPoints() {
        start = poseFactory.of(RobotConstants.Auto2TipTurretConfig.START_X, RobotConstants.Auto2TipTurretConfig.START_Y,
                RobotConstants.Auto2TipTurretConfig.START_HEADING_DEG);
        point1 = poseFactory.of(RobotConstants.Auto2TipTurretConfig.POINT1_X, RobotConstants.Auto2TipTurretConfig.POINT1_Y, RobotConstants.Auto2TipTurretConfig.POINT1_HEADING_DEG);
        point1Control1 = poseFactory.of(RobotConstants.Auto2TipTurretConfig.POINT1_CONTROL1_X, RobotConstants.Auto2TipTurretConfig.POINT1_CONTROL1_Y, 0);
        point2 = poseFactory.of(RobotConstants.Auto2TipTurretConfig.POINT2_X, RobotConstants.Auto2TipTurretConfig.POINT2_Y, RobotConstants.Auto2TipTurretConfig.POINT2_HEADING_DEG);
        point3 = poseFactory.of(RobotConstants.Auto2TipTurretConfig.POINT3_X, RobotConstants.Auto2TipTurretConfig.POINT3_Y, RobotConstants.Auto2TipTurretConfig.POINT3_HEADING_DEG);
        point3Control1 = poseFactory.of(RobotConstants.Auto2TipTurretConfig.POINT3_CONTROL1_X, RobotConstants.Auto2TipTurretConfig.POINT3_CONTROL1_Y, 0);
        point4 = poseFactory.of(RobotConstants.Auto2TipTurretConfig.POINT4_X, RobotConstants.Auto2TipTurretConfig.POINT4_Y, RobotConstants.Auto2TipTurretConfig.POINT4_HEADING_DEG);
        point4Control1 = poseFactory.of(RobotConstants.Auto2TipTurretConfig.POINT4_CONTROL1_X, RobotConstants.Auto2TipTurretConfig.POINT4_CONTROL1_Y, 0);
        point5 = poseFactory.of(RobotConstants.Auto2TipTurretConfig.POINT5_X, RobotConstants.Auto2TipTurretConfig.POINT5_Y, RobotConstants.Auto2TipTurretConfig.POINT5_HEADING_DEG);
        point6 = poseFactory.of(RobotConstants.Auto2TipTurretConfig.POINT6_X, RobotConstants.Auto2TipTurretConfig.POINT6_Y, RobotConstants.Auto2TipTurretConfig.POINT6_HEADING_DEG);
        point7 = poseFactory.of(RobotConstants.Auto2TipTurretConfig.POINT7_X, RobotConstants.Auto2TipTurretConfig.POINT7_Y, RobotConstants.Auto2TipTurretConfig.POINT7_HEADING_DEG);
        point7Control1 = poseFactory.of(RobotConstants.Auto2TipTurretConfig.POINT7_CONTROL1_X, RobotConstants.Auto2TipTurretConfig.POINT7_CONTROL1_Y, 0);
        point8 = poseFactory.of(RobotConstants.Auto2TipTurretConfig.POINT8_X, RobotConstants.Auto2TipTurretConfig.POINT8_Y, RobotConstants.Auto2TipTurretConfig.POINT8_HEADING_DEG);
        point9 = poseFactory.of(RobotConstants.Auto2TipTurretConfig.POINT9_X, RobotConstants.Auto2TipTurretConfig.POINT9_Y, RobotConstants.Auto2TipTurretConfig.POINT9_HEADING_DEG);
        point10 = poseFactory.of(RobotConstants.Auto2TipTurretConfig.POINT10_X, RobotConstants.Auto2TipTurretConfig.POINT10_Y, RobotConstants.Auto2TipTurretConfig.POINT10_HEADING_DEG);
        point10Control1 = poseFactory.of(RobotConstants.Auto2TipTurretConfig.POINT10_CONTROL1_X, RobotConstants.Auto2TipTurretConfig.POINT10_CONTROL1_Y, 0);
    }

    /**
     * Re-reads the points from Panels and, the first time and whenever the START values were
     * edited, gives the follower (and the TeleOp hand-off) the new start pose. The follower is
     * only touched when the start changed, not on every loop.
     */
    private void syncStartPose() {
        refreshPoints();
        if (!startApplied
                || RobotConstants.Auto2TipTurretConfig.START_X != appliedStartX
                || RobotConstants.Auto2TipTurretConfig.START_Y != appliedStartY
                || RobotConstants.Auto2TipTurretConfig.START_HEADING_DEG != appliedStartHeadingDeg) {
            follower.setPose(start);
            follower.update();
            // Hand-off to TeleOp starts at the auto start pose, in case auto is
            // stopped before it ever moves.
            blackboard.put(RobotBlackboard.LAST_AUTO_POSE, start);
            appliedStartX = RobotConstants.Auto2TipTurretConfig.START_X;
            appliedStartY = RobotConstants.Auto2TipTurretConfig.START_Y;
            appliedStartHeadingDeg = RobotConstants.Auto2TipTurretConfig.START_HEADING_DEG;
            startApplied = true;
        }
    }

    // Autonomous routine. Ramp positions and waits follow TestAuto ("2_Tip_Auto"):
    // ramp down (C) while collecting, 750 ms after the intake starts, 1500 ms at the pick-up
    // point and 200 ms after the intake stops.
    public Command autoRoutine() {
        return sequential(
                turretOff(),
                // Wait at the start position, shoot from there, then start the intake.
                waitMs(RobotConstants.Auto2TipTurretConfig.WAIT_BEFORE_FIRST_SHOT_MS),
                shootBalls(),
                nextShotAt(ShotSpot.POINT3),
                runIntakeAndTransfer(),
                // Curve to point 1, then into the corner (point 2) to pick those balls.
                follow(follower, path1()),
                follow(follower, path2()),
                waitMs(RobotConstants.Auto2TipTurretConfig.WAIT_AFTER_INTAKE_START_MS),
                // The intake and transfer stop at point 2, before driving on: they are off
                // all the way to point 3.
                stopIntakeAndTransfer(),
                // To point 3 (the TOP_ANGLE_SHOOT spot). The turret stays off (disabled)
                // for the shot, then tracks the hive again.
                turretOff(),
                follow(follower, path3()),

                waitMs(RobotConstants.Auto2TipTurretConfig.WAIT_AFTER_INTAKE_STOP_MS),
                // Shoot and lower the ramp at the same time.
                parallel(
                        shootBalls(),
                        flowerPositionDown()
                ),
                nextShotAt(ShotSpot.POINT5),
                parallel(
                        turretTrackHive(),
                        runIntakeAndTransfer()
                ),

                waitMs(RobotConstants.Auto2TipTurretConfig.WAIT_AFTER_INTAKE_START_MS),
                follow(follower, path4()),
                instant(() -> outtake.setGateOpen(true)),
                runIntakeAndTransfer(),
                follow(follower, path5()),

                // Arrived at point 5: hold the turret still while the rest of the balls leave.
                instant(() -> setTurretShotFreeze(true)),
                waitMs(RobotConstants.Auto2TipTurretConfig.POINT5_FEED_TIME_MS),
                stopIntakeAndTransfer(),
                instant(() -> {
                    outtake.setGateOpen(false);
                    setTurretShotFreeze(false);
                }),
                nextShotAt(ShotSpot.POINT10),
                // Points 6 and 7 back to back, nothing in between.
                follow(follower, path6()),
                flowerPositionUp(),
                follow(follower, path7()),
                // At point 7 the ramp goes down and the intake runs.
                parallel(
                        flowerPositionDown(),
                        runIntakeAndTransfer()
                ),
                waitMs(RobotConstants.Auto2TipTurretConfig.WAIT_AFTER_INTAKE_START_MS),
                // Into the wall (point 8), then back out to point 9.
                follow(follower, path8()),
                waitMs(RobotConstants.Auto2TipTurretConfig.WAIT_AT_WALL_MS),
                follow(follower, path9()),
                // The intake and transfer stop at point 9: they are off all the way to point 10.
                stopIntakeAndTransfer(),
                flowerPositionUp(),
                // To point 10 with the ramp down and shoot.
                follow(follower, path10()),
                waitMs(RobotConstants.Auto2TipTurretConfig.WAIT_AFTER_INTAKE_STOP_MS),
                parallel(
                        flowerPositionDown(),
                        shootBalls()
                )
        );
    }

    /** Switches the flywheels to the RPM and P of the given shot spot. */
    private Command nextShotAt(ShotSpot spot) {
        return instant(() -> nextShot = spot);
    }

    /** Moves the flower ramp up (position A, the one used for shooting). */
    public Command flowerPositionUp() {
        return instant(() -> flowerServo.setPosition(RobotConstants.FlowerRamp.POSITION_A));
    }

    /** Moves the flower ramp down (the collecting position, same as {@link TestAuto}). */
    public Command flowerPositionDown() {
        return instant(() -> flowerServo.setPosition(RobotConstants.FlowerRamp.POSITION_C));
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
     * Stops tracking the hive and turns the turret to 0: straight ahead on the robot, the
     * way it pointed when its zero was taken. It holds that until {@link #turretTrackHive()}.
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

    /**
     * Locks the turret where it points right now: it holds that angle with the encoder and
     * pushes back if it is knocked (unlike {@link #turretOff()}, where it can drift). It
     * holds until {@link #turretTrackHive()}. The shot is then aimed by the robot's heading.
     */
    public Command turretLockInPlace() {
        return instant(() -> {
            if (turret != null) {
                turret.lockInPlace();
            }
        });
    }

    /** Makes the turret track the hive again after {@link #turretLockInPlace()}, {@link #turretOff()} or {@link #turretStraightAhead()}. */
    public Command turretTrackHive() {
        return instant(() -> {
            if (turret != null) {
                turret.setMode(TurretSubsystem.TurretMode.TRACKING);
            }
        });
    }

    /** Holds the turret still during a shot (see {@link TurretSubsystem#setShotFreeze}). */
    private void setTurretShotFreeze(boolean freeze) {
        if (turret != null) {
            turret.setShotFreeze(freeze);
        }
    }

    /**
     * @return true when a shot does not have to wait for the turret any longer: there is no
     *         turret, it is turned off ({@link #turretOff()}), a fault has stopped it
     *         (waiting will not move it), it is tracking and
     *         on the hive, or it is holding a fixed angle ({@link #turretLockInPlace()},
     *         {@link #turretStraightAhead()})
     *         and has reached it
     */
    private boolean turretReadyToShoot() {
        if (turret == null || turret.hasEncoderFault()
                || turret.getMode() == TurretSubsystem.TurretMode.DISABLED) {
            return true;
        }
        return turret.getMode() == TurretSubsystem.TurretMode.HOME
                ? turret.isOnTarget()
                : turret.isAimedAtTarget();
    }

    /**
     * Shoots the balls held by the robot: waits until both flywheels are at speed (or
     * {@link RobotConstants.Auto#SPIN_UP_TIMEOUT_MS} passes), waits until the turret is on
     * the hive, or at the angle it was told to hold (or
     * {@link RobotConstants.Turret#AIM_WAIT_TIMEOUT_MS} passes), opens the gate,
     * feeds for {@link RobotConstants.Auto#FEED_TIME_MS}, then closes the gate. The flywheels
     * run at the next shot spot's RPM and P (see {@link #setShooterTarget}).
     */
    public Command shootBalls() {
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
                // Do not fire while the turret is still swinging to where it has to point.
                race(
                        waitUntil(() -> turretReadyToShoot()),
                        waitMs(RobotConstants.Turret.AIM_WAIT_TIMEOUT_MS)
                ),
                instant(() -> {
                    // The turret stays perfectly still while the balls leave.
                    setTurretShotFreeze(true);
                    outtake.setGateOpen(true);
                }),
                waitMs(RobotConstants.Auto.GATE_OPEN_WAIT_MS),
                instant(() -> {
                    intake.intake();
                    intake.transfer();
                }),
                waitMs(RobotConstants.Auto.FEED_TIME_MS),
                instant(() -> {
                    intake.stop();
                    outtake.setGateOpen(false);
                    setTurretShotFreeze(false);
                })
        );
    }

    /**
     * Sets the flywheels to the RPM and P of the next shot spot (see {@link ShotSpot}).
     * The values are read every loop, so a Panels edit takes effect right away.
     */
    private void setShooterTarget(Pose pose) {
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
            flowerServo.setPosition(RobotConstants.FlowerRamp.POSITION_A);

            telemetry.addLine("2_TIP_TURRET_AUTO ready");
            telemetry.addData("Start X / Y / Heading", "%.1f in / %.1f in / %.1f deg",
                    RobotConstants.Auto2TipTurretConfig.START_X, RobotConstants.Auto2TipTurretConfig.START_Y,
                    RobotConstants.Auto2TipTurretConfig.START_HEADING_DEG);
            telemetry.addLine("Path points and values: edit them in Panels (RobotConstants.Auto2TipTurretConfig) before Play.");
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
                // Flywheels track the robot's current shot target throughout the auto,
                // so they are already near speed when the next shot starts.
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
            telemetry.addData("Outtake Gate", outtake.isGateOpen() ? "OPEN" : "CLOSED");
            telemetry.addData("Flower servo command", "%.2f", flowerServo.getPosition());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        follower.stop();
        outtake.stop();
        flowerServo.setPosition(RobotConstants.FlowerRamp.POSITION_A);
        if (turret != null) {
            turret.stop();
        }
    }

    public Path path1() {
        return Paths.curve(start, point1Control1, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).linear(point1, point2);
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3).linear(point2, point3);
    }

    public Path path4() {
        return Paths.curve(point3, point4Control1, point4).linear(point3, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).linear(point4, point5);
    }

    public Path path6() {
        return Paths.line(point5, point6).linear(point5, point6);
    }

    public Path path7() {
        return Paths.curve(point6, point7Control1, point7).linear(point6, point7);
    }

    public Path path8() {
        return Paths.line(point7, point8).linear(point7, point8);
    }

    public Path path9() {
        return Paths.line(point8, point9).linear(point8, point9);
    }

    public Path path10() {
        return Paths.curve(point9, point10Control1, point10).linear(point9, point10);
    }
}
