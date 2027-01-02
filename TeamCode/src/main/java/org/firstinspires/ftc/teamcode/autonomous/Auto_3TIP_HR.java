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
import com.pedropathing.ivy.behaviors.EndCondition;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.RobotConstants.ThreeTipHRConfig;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.misc.FieldDrawing;
import org.firstinspires.ftc.teamcode.misc.RobotBlackboard;

@Autonomous(name = "3TIP_HR", group = "Autonomous",
        preselectTeleOp = RobotConstants.OpModeNames.TELEOP_AFTER_AUTO)
public class Auto_3TIP_HR extends LinearOpMode {
    private static final boolean TURRET_ENABLED = true;

    private enum ShotSpot {
        FIRST, POINT3, POINT5, POINT8, POINT10;

        double turretDeg() {
            switch (this) {
                case FIRST: return ThreeTipHRConfig.FIRST_SHOT_TURRET_DEG;
                case POINT3: return ThreeTipHRConfig.POINT3_TURRET_DEG;
                case POINT5: return ThreeTipHRConfig.POINT5_TURRET_DEG;
                case POINT8: return ThreeTipHRConfig.POINT8_TURRET_DEG;
                default: return ThreeTipHRConfig.POINT10_TURRET_DEG;
            }
        }

        double rpm() {
            switch (this) {
                case FIRST: return ThreeTipHRConfig.FIRST_SHOT_RPM;
                case POINT3: return ThreeTipHRConfig.POINT3_SHOT_RPM;
                case POINT5: return ThreeTipHRConfig.POINT5_SHOT_RPM;
                case POINT8: return ThreeTipHRConfig.POINT8_SHOT_RPM;
                default: return ThreeTipHRConfig.POINT10_SHOT_RPM;
            }
        }

        double p() {
            switch (this) {
                case FIRST: return ThreeTipHRConfig.FIRST_SHOT_P;
                case POINT3: return ThreeTipHRConfig.POINT3_SHOT_P;
                case POINT5: return ThreeTipHRConfig.POINT5_SHOT_P;
                case POINT8: return ThreeTipHRConfig.POINT8_SHOT_P;
                default: return ThreeTipHRConfig.POINT10_SHOT_P;
            }
        }
    }

    private ShotSpot nextShot = ShotSpot.FIRST;

    private static final ShotSpot[] SHOT_SPOTS = ShotSpot.values();
    private final String[] shotNotes = new String[SHOT_SPOTS.length];
    private String stuckNotes = "";

    private Follower follower;
    private IntakeSubsystem intake;
    private OuttakeSubsystem outtake;
    private TurretSubsystem turret;
    private Servo flowerServo;

    private long readyWaitStartNanos;
    private boolean robotStill;
    private long robotStillSinceNanos;

    private static final double STUCK_MOVE_IN = 0.5;
    private static final double STUCK_TURN_DEG = 3.0;

    private boolean stuckWatchStarted;
    private double stuckWatchX;
    private double stuckWatchY;
    private double stuckWatchHeading;
    private long stuckWatchSinceNanos;
    private boolean stuckOnThisPath;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private Pose start;
    private Pose point0;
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

    private boolean startApplied = false;
    private double appliedStartX;
    private double appliedStartY;
    private double appliedStartHeadingDeg;

    private void refreshPoints() {
        start = poseFactory.of(ThreeTipHRConfig.START_X, ThreeTipHRConfig.START_Y, ThreeTipHRConfig.START_HEADING_DEG);
        point0 = poseFactory.of(ThreeTipHRConfig.POINT0_X, ThreeTipHRConfig.POINT0_Y, ThreeTipHRConfig.POINT0_HEADING_DEG);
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

    private void syncStartPose() {
        refreshPoints();
        if (!startApplied
                || ThreeTipHRConfig.START_X != appliedStartX
                || ThreeTipHRConfig.START_Y != appliedStartY
                || ThreeTipHRConfig.START_HEADING_DEG != appliedStartHeadingDeg) {
            follower.setPose(start);
            follower.update();
            blackboard.put(RobotBlackboard.LAST_AUTO_POSE, start);
            appliedStartX = ThreeTipHRConfig.START_X;
            appliedStartY = ThreeTipHRConfig.START_Y;
            appliedStartHeadingDeg = ThreeTipHRConfig.START_HEADING_DEG;
            startApplied = true;
        }
    }

    public Command autoRoutine() {
        return inOrder(
                driveToShot(path0(), point0),
                shootFirst(),
                nextShotAt(ShotSpot.POINT3),
                runIntakeAndTransfer(),
                driveIntoCorner(),
                waitMs(ThreeTipHRConfig.WAIT_AFTER_INTAKE_START_MS),
                stopIntakeAndTransfer(),
                driveToShot(path3(), point3),
                shootWhenReady(point3),
                nextShotAt(ShotSpot.POINT5),
                flowerDown(),
                runIntakeAndTransfer(),
                followPath(path4()),
                waitForTurret(),
                instant(() -> outtake.setGateOpen(true)),
                runIntakeAndTransfer(),
                followPath(path5()),
                instant(() -> {
                    freezeTurretOnAngle();
                    noteShot(point5, 0.0, turretOnAngle() ? "" : "turret");
                }),
                waitMs(ThreeTipHRConfig.POINT5_FEED_TIME_MS),
                stopIntakeAndTransfer(),
                instant(() -> {
                    outtake.setGateOpen(false);
                    setTurretShotFreeze(false);
                }),
                nextShotAt(ShotSpot.POINT8),
                parallel(
                        followPath(path6()),
                        inOrder(
                                waitMs(ThreeTipHRConfig.FLOWER_UP_DELAY_MS),
                                flowerUp(),
                                waitMs(ThreeTipHRConfig.PATH6_FLOWER_UP_TIME_MS),
                                flowerDown()
                        )
                ),
                runIntakeAndTransfer(),
                followPath(path7()),
                waitMs(ThreeTipHRConfig.WAIT_AT_WALL_MS),
                parallel(
                        driveToShot(path8(), point8),
                        inOrder(waitMs(ThreeTipHRConfig.FLOWER_UP_DELAY_MS), flowerUp())
                ),
                shootWhenReady(point8),
                nextShotAt(ShotSpot.POINT10),
                runIntakeAndTransfer(),
                followPath(path9()),
                waitMs(ThreeTipHRConfig.WAIT_AT_POINT9_MS),
                driveToShot(path10(), point10),
                shootWhenReady(point10),
                followPath(path11())
        );
    }

    private static Command inOrder(Command... steps) {
        final int[] index = {0};
        Runnable moveOn = () -> {
            while (index[0] < steps.length && steps[index[0]].done()) {
                steps[index[0]].end(EndCondition.NATURALLY);
                index[0]++;
                if (index[0] < steps.length) {
                    steps[index[0]].start();
                }
            }
        };
        return Command.build()
                .setStart(() -> {
                    index[0] = 0;
                    if (steps.length > 0) {
                        steps[0].start();
                        moveOn.run();
                    }
                })
                .setExecute(() -> {
                    if (index[0] < steps.length) {
                        steps[index[0]].execute();
                        moveOn.run();
                    }
                })
                .setDone(() -> index[0] >= steps.length)
                .setEnd(endCondition -> {
                    if (index[0] < steps.length) {
                        steps[index[0]].end(endCondition);
                        index[0] = steps.length;
                    }
                });
    }

    private Command driveIntoCorner() {
        if (ThreeTipHRConfig.JOIN_PATHS_1_AND_2) {
            return followPath(Paths.path(path1(), path2()));
        }
        return inOrder(followPath(path1()), followPath(path2()));
    }

    private Command followPath(Path path) {
        return Command.build()
                .setStart(() -> startPath(path))
                .setDone(() -> pathFinished() || robotStuck());
    }

    private void startPath(Path path) {
        follower.follow(path);
        stuckWatchStarted = false;
        stuckOnThisPath = false;
    }

    private boolean pathFinished() {
        return follower.currentSegment() == null;
    }

    private boolean robotStuck() {
        if (stuckOnThisPath) {
            return true;
        }
        double stuckMs = ThreeTipHRConfig.PATH_STUCK_MS;
        if (stuckMs <= 0.0) {
            return false;
        }
        Pose pose = follower.pose();
        long now = System.nanoTime();
        boolean moved = !stuckWatchStarted
                || Math.hypot(pose.x() - stuckWatchX, pose.y() - stuckWatchY) > STUCK_MOVE_IN
                || Math.abs(Angle.normalizeSigned(pose.heading() - stuckWatchHeading))
                > Math.toRadians(STUCK_TURN_DEG);
        if (moved) {
            stuckWatchStarted = true;
            stuckWatchX = pose.x();
            stuckWatchY = pose.y();
            stuckWatchHeading = pose.heading();
            stuckWatchSinceNanos = now;
            return false;
        }
        if ((now - stuckWatchSinceNanos) / 1.0e6 < stuckMs) {
            return false;
        }
        stuckOnThisPath = true;
        String place = String.format("(%.1f, %.1f)", pose.x(), pose.y());
        stuckNotes = stuckNotes.isEmpty() ? place : stuckNotes + " " + place;
        RobotLog.ww("3TIP_HR", "Robot stuck at %s, %.1f in before the end of its path:"
                + " going on with the routine", place, follower.distanceToEndpoint());
        return true;
    }

    public Command flowerUp() {
        return instant(() -> flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP));
    }

    public Command flowerDown() {
        return instant(() -> flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_DOWN));
    }

    public Command runIntakeAndTransfer() {
        return instant(() -> {
            intake.intake();
            intake.transfer();
        });
    }

    public Command stopIntakeAndTransfer() {
        return instant(() -> intake.stop());
    }

    public Command turretOff() {
        return instant(() -> {
            if (turret != null) {
                turret.setMode(TurretSubsystem.TurretMode.DISABLED);
            }
        });
    }

    public Command turretOn() {
        return instant(() -> {
            if (turret != null) {
                turret.setMode(TurretSubsystem.TurretMode.HOME);
            }
        });
    }

    private void setTurretShotFreeze(boolean freeze) {
        if (turret != null) {
            turret.setShotFreeze(freeze);
        }
    }

    private void freezeTurretOnAngle() {
        setTurretShotFreeze(turretOnAngle());
    }

    private boolean turretOnAngle() {
        if (turret == null || turret.hasEncoderFault()
                || turret.getMode() != TurretSubsystem.TurretMode.HOME) {
            return true;
        }
        return turret.isOnTarget();
    }

    private Command waitForTurret() {
        final long[] startNanos = {0};
        return Command.build()
                .setStart(() -> startNanos[0] = System.nanoTime())
                .setDone(() -> turretOnAngle()
                        || (System.nanoTime() - startNanos[0]) / 1.0e6
                        >= ThreeTipHRConfig.SHOT_READY_TIMEOUT_MS);
    }

    public Command shootFirst() {
        return inOrder(
                waitUntilReadyToShoot(point0, ThreeTipHRConfig.FIRST_SHOT_READY_TIMEOUT_MS),
                feedBalls()
        );
    }

    private Command shootWhenReady(Pose shotPose) {
        return inOrder(
                waitUntilReadyToShoot(shotPose, ThreeTipHRConfig.SHOT_READY_TIMEOUT_MS),
                feedBalls()
        );
    }

    private Command driveToShot(Path path, Pose shotPose) {
        return Command.build()
                .setStart(() -> startPath(path))
                .setDone(() -> pathFinished() || stoppedCloseTo(shotPose) || robotStuck())
                .setEnd(endCondition -> {
                    if (endCondition == EndCondition.NATURALLY) {
                        follower.hold(shotPose);
                    }
                });
    }

    private boolean stoppedCloseTo(Pose shotPose) {
        Pose pose = follower.pose();
        double inchesAway = Math.hypot(shotPose.x() - pose.x(), shotPose.y() - pose.y());
        return inchesAway <= ThreeTipHRConfig.SHOT_ARRIVE_DISTANCE_IN
                && follower.velocity().linSpeed() <= ThreeTipHRConfig.SHOT_MAX_SPEED_IN_PER_S;
    }

    private Command waitUntilReadyToShoot(Pose shotPose, double timeoutMs) {
        return Command.build()
                .setStart(() -> {
                    readyWaitStartNanos = System.nanoTime();
                    robotStill = false;
                })
                .setDone(() -> readyOrTimedOut(shotPose, timeoutMs));
    }

    private boolean readyOrTimedOut(Pose shotPose, double timeoutMs) {
        long now = System.nanoTime();
        String waitingFor = robotNotStill(shotPose);
        if (!waitingFor.isEmpty()) {
            robotStill = false;
        } else if (!robotStill) {
            robotStill = true;
            robotStillSinceNanos = now;
        }
        if (robotStill
                && (now - robotStillSinceNanos) / 1.0e6 < ThreeTipHRConfig.SHOT_SETTLE_MS) {
            waitingFor = "robot to stay still";
        }
        if (!turretOnAngle()) {
            waitingFor += " turret";
        }
        if (!outtake.atSpeed()) {
            waitingFor += " flywheels";
        }
        waitingFor = waitingFor.trim();
        double waitedMs = (now - readyWaitStartNanos) / 1.0e6;
        if (!waitingFor.isEmpty() && waitedMs < timeoutMs) {
            return false;
        }
        noteShot(shotPose, waitedMs, waitingFor);
        return true;
    }

    private String robotNotStill(Pose shotPose) {
        StringBuilder text = new StringBuilder();
        double headingOffDeg = headingOffDegrees(shotPose);
        if (Math.abs(headingOffDeg) > ThreeTipHRConfig.SHOT_HEADING_TOLERANCE_DEG) {
            text.append(String.format("robot heading (%.1f deg off) ", headingOffDeg));
        }
        double speed = follower.velocity().linSpeed();
        if (speed > ThreeTipHRConfig.SHOT_MAX_SPEED_IN_PER_S) {
            text.append(String.format("robot to stop (%.1f in/s) ", speed));
        }
        double turnDegPerSec = Math.toDegrees(follower.velocity().omega);
        if (Math.abs(turnDegPerSec) > ThreeTipHRConfig.SHOT_MAX_TURN_DEG_PER_S) {
            text.append(String.format("robot to stop turning (%.0f deg/s) ", turnDegPerSec));
        }
        return text.toString().trim();
    }

    private double headingOffDegrees(Pose shotPose) {
        return Math.toDegrees(
                Angle.normalizeSigned(follower.pose().heading() - shotPose.heading()));
    }

    private void noteShot(Pose shotPose, double waitedMs, String waitingFor) {
        String turretText;
        if (turret == null) {
            turretText = "no turret";
        } else {
            turretText = String.format("turret %.1f (wanted %.1f)",
                    turret.getCurrentAngleDegrees(), nextShot.turretDeg());
            if (turret.hasEncoderFault()) {
                turretText += " TURRET STOPPED: ENCODER FAULT";
            } else if (turret.getMode() != TurretSubsystem.TurretMode.HOME) {
                turretText += " TURRET OFF";
            }
        }
        String note = String.format("%s after %.0f ms. Heading %.1f deg off, %s, RPM %.0f / %.0f"
                        + " (wanted %.0f)",
                waitingFor.isEmpty() ? "ready" : "NOT READY (" + waitingFor + ")",
                waitedMs, headingOffDegrees(shotPose), turretText,
                outtake.getLeftRpm(), outtake.getRightRpm(), nextShot.rpm());
        shotNotes[nextShot.ordinal()] = note;
        RobotLog.ii("3TIP_HR", "Shot %s: %s", nextShot, note);
    }

    public Command feedBalls() {
        return inOrder(
                instant(() -> {
                    freezeTurretOnAngle();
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

    private Command nextShotAt(ShotSpot spot) {
        return instant(() -> {
            nextShot = spot;
            setTurretTarget();
            setShooterTarget();
        });
    }

    private void setShooterTarget() {
        outtake.outtakeAt(nextShot.rpm(), nextShot.p());
    }

    private void setTurretTarget() {
        if (turret != null) {
            turret.setHomeAngle(Math.toRadians(nextShot.turretDeg()));
        }
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        intake = new IntakeSubsystem(hardwareMap);
        outtake = new OuttakeSubsystem(hardwareMap);
        flowerServo = hardwareMap.get(Servo.class, RobotConstants.FlowerRamp.NAME);
        flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP);
        follower = Constants.create(hardwareMap);
        syncStartPose();

        if (TURRET_ENABLED) {
            turret = new TurretSubsystem(hardwareMap);
            turret.setMode(TurretSubsystem.TurretMode.HOME);
            setTurretTarget();
        }

        if (ThreeTipHRConfig.BULK_READS) {
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            }
        }

        while (opModeInInit()) {
            int turretZeroTicks;
            if (turret != null) {
                turret.resetAngle();
                turretZeroTicks = turret.getZeroOffsetTicks();
            } else {
                turretZeroTicks = TurretSubsystem.readEncoderTicks(hardwareMap);
            }
            if (isStopRequested()) {
                break;
            }
            blackboard.put(RobotBlackboard.LAST_AUTO_TURRET_ZERO_TICKS, turretZeroTicks);
            syncStartPose();
            flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP);

            telemetry.addLine("3TIP_HR ready");
            telemetry.addData("Start X / Y / Heading", "%.1f in / %.1f in / %.1f deg",
                    ThreeTipHRConfig.START_X, ThreeTipHRConfig.START_Y,
                    ThreeTipHRConfig.START_HEADING_DEG);
            if (turret == null) {
                telemetry.addLine("Turret: DISABLED in this auto (TURRET_ENABLED = false)");
            }
            telemetry.addLine("Point the turret STRAIGHT FORWARD (same way as the robot)."
                    + " Its zero is taken when you press Play.");
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) {
            return;
        }
        syncStartPose();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            FieldDrawing.draw(follower.pose(), turret);
            if (!isStopRequested()) {
                blackboard.put(RobotBlackboard.LAST_AUTO_POSE, follower.pose());
                if (turret != null) {
                    setTurretTarget();
                    turret.update(follower.pose());
                }
                setShooterTarget();
            }
            Scheduler.execute();
            intake.update();
            outtake.update();

            Pose pose = follower.pose();
            telemetry.addData("Pose", "x %.1f in, y %.1f in, heading %.1f deg",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Next shot", "%s: %.0f RPM", nextShot, nextShot.rpm());
            telemetry.addData("Outtake RPM (L/R)", "%.0f / %.0f (atSpeed=%b)",
                    outtake.getLeftRpm(), outtake.getRightRpm(), outtake.atSpeed());
            if (turret == null) {
                telemetry.addData("Turret", "DISABLED (TURRET_ENABLED = false)");
            } else {
                telemetry.addData("Turret", "%.1f deg on robot (wanted %.1f)",
                        turret.getCurrentAngleDegrees(), nextShot.turretDeg());
                if (turret.hasEncoderFault()) {
                    telemetry.addLine("!! TURRET STOPPED: ENCODER FAULT");
                }
            }
            for (ShotSpot spot : SHOT_SPOTS) {
                if (shotNotes[spot.ordinal()] != null) {
                    telemetry.addData("Shot " + spot, shotNotes[spot.ordinal()]);
                }
            }
            if (!stuckNotes.isEmpty()) {
                telemetry.addData("STUCK: path ended early at", stuckNotes);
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

    private Path fastLeg(Path path, Pose from, Pose to, boolean tailFirst) {
        if (!ThreeTipHRConfig.FAST_HEADINGS) {
            return path.linear(from, to);
        }
        Curve curve = path.curve;
        double turnIn = Range.clip(ThreeTipHRConfig.FAST_TURN_IN_FRACTION, 0.02, 0.45);
        double turnOut = Range.clip(ThreeTipHRConfig.FAST_TURN_OUT_FRACTION, 0.02, 0.45);
        Interpolator along = tailFirst
                ? Interpolator.geometric((c, t) -> Angle.normalize(c.tangent(t).theta() + Math.PI))
                : Interpolator.tangent;
        double alongAfterTurnIn = along.interpolate(curve, curve.parameter(turnIn));
        double alongBeforeTurnOut = along.interpolate(curve, curve.parameter(1.0 - turnOut));
        return path.heading(Interpolator.piecewise()
                .until(turnIn, Interpolator.linear(from.heading(), alongAfterTurnIn))
                .until(1.0 - turnOut, along)
                .until(1.0, Interpolator.linear(alongBeforeTurnOut, to.heading())));
    }

    private static Path evenTurn(Path path, Pose from, Pose to, boolean clockwise) {
        double shortWay = Angle.normalizeSigned(to.heading() - from.heading());
        if (Math.abs(shortWay) < Math.PI / 2.0) {
            return path.linear(from, to);
        }
        double startHeading = Angle.normalize(from.heading());
        double counterclockwise = Angle.normalize(to.heading() - from.heading());
        double turn = clockwise ? counterclockwise - 2.0 * Math.PI : counterclockwise;
        return path.heading((curve, t) -> Angle.normalize(startHeading + turn * t));
    }

    public Path path0() {
        return Paths.line(start, point0).linear(start, point0);
    }

    public Path path1() {
        return evenTurn(Paths.curve(point0, point1Control1, point1), point0, point1,
                ThreeTipHRConfig.POINT1_TURN_CLOCKWISE);
    }

    public Path path2() {
        return Paths.line(point1, point2).linear(point1, point2);
    }

    public Path path3() {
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
        return fastLeg(Paths.curve(point7, point8Control1, point8), point7, point8, true);
    }

    public Path path9() {
        return fastLeg(Paths.curve(point8, point9Control1, point9), point8, point9, false);
    }

    public Path path10() {
        return fastLeg(Paths.line(point9, point10), point9, point10, true);
    }

    public Path path11() {
        return fastLeg(Paths.line(point10, point11), point10, point11, false);
    }
}
