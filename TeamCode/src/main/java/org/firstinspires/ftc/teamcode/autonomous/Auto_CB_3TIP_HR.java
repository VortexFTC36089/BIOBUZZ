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
import org.firstinspires.ftc.teamcode.RobotConstants.CBThreeTipHRConfig;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.misc.FieldDrawing;
import org.firstinspires.ftc.teamcode.misc.RobotBlackboard;

@Autonomous(name = "CB_3TIP_HR", group = "Autonomous",
        preselectTeleOp = RobotConstants.OpModeNames.TELEOP_AFTER_AUTO)
public class Auto_CB_3TIP_HR extends LinearOpMode {
    private static final String LOG_TAG = "CB_3TIP_HR";

    private static final double AUTO_LENGTH_MS = 30_000.0;

    private enum ShotSpot {
        FIRST,
        SECOND,
        THIRD;

        double turretDeg() {
            return CBThreeTipHRConfig.TURRET_DEG;
        }

        double rpm() {
            switch (this) {
                case FIRST: return CBThreeTipHRConfig.FIRST_SHOT_RPM;
                case SECOND: return CBThreeTipHRConfig.SECOND_SHOT_RPM;
                default: return CBThreeTipHRConfig.THIRD_SHOT_RPM;
            }
        }

        double p() {
            switch (this) {
                case FIRST: return CBThreeTipHRConfig.FIRST_SHOT_P;
                case SECOND: return CBThreeTipHRConfig.SECOND_SHOT_P;
                default: return CBThreeTipHRConfig.THIRD_SHOT_P;
            }
        }
    }

    private ShotSpot nextShot = ShotSpot.FIRST;

    private Follower follower;
    private IntakeSubsystem intake;
    private OuttakeSubsystem outtake;
    private TurretSubsystem turret;
    private Servo flowerServo;

    private long playNanos;

    private static final ShotSpot[] SHOT_SPOTS = ShotSpot.values();
    private final String[] shotNotes = new String[SHOT_SPOTS.length];
    private String parkNote = "";
    private String stuckNotes = "";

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
    private Pose shoot;
    private Pose flower;
    private Pose wall;
    private Pose flowerBackControl1;
    private Pose cornerApproach;
    private Pose cornerControl1;
    private Pose corner;
    private Pose cornerBackControl1;
    private Pose park;
    private Pose parkControl1;

    private boolean startApplied = false;
    private double appliedStartX;
    private double appliedStartY;
    private double appliedStartHeadingDeg;

    private void refreshPoints() {
        start = poseFactory.of(CBThreeTipHRConfig.START_X, CBThreeTipHRConfig.START_Y, CBThreeTipHRConfig.START_HEADING_DEG);
        shoot = poseFactory.of(CBThreeTipHRConfig.SHOOT_X, CBThreeTipHRConfig.SHOOT_Y, CBThreeTipHRConfig.SHOOT_HEADING_DEG);
        flower = poseFactory.of(CBThreeTipHRConfig.FLOWER_X, CBThreeTipHRConfig.FLOWER_Y, CBThreeTipHRConfig.FLOWER_HEADING_DEG);
        wall = poseFactory.of(CBThreeTipHRConfig.WALL_X, CBThreeTipHRConfig.WALL_Y, CBThreeTipHRConfig.WALL_HEADING_DEG);
        flowerBackControl1 = poseFactory.of(CBThreeTipHRConfig.FLOWER_BACK_CONTROL1_X, CBThreeTipHRConfig.FLOWER_BACK_CONTROL1_Y, 0);
        cornerApproach = poseFactory.of(CBThreeTipHRConfig.CORNER_APPROACH_X, CBThreeTipHRConfig.CORNER_APPROACH_Y, CBThreeTipHRConfig.CORNER_APPROACH_HEADING_DEG);
        cornerControl1 = poseFactory.of(CBThreeTipHRConfig.CORNER_CONTROL1_X, CBThreeTipHRConfig.CORNER_CONTROL1_Y, 0);
        corner = poseFactory.of(CBThreeTipHRConfig.CORNER_X, CBThreeTipHRConfig.CORNER_Y, CBThreeTipHRConfig.CORNER_HEADING_DEG);
        cornerBackControl1 = poseFactory.of(CBThreeTipHRConfig.CORNER_BACK_CONTROL1_X, CBThreeTipHRConfig.CORNER_BACK_CONTROL1_Y, 0);
        park = poseFactory.of(CBThreeTipHRConfig.PARK_X, CBThreeTipHRConfig.PARK_Y, CBThreeTipHRConfig.PARK_HEADING_DEG);
        parkControl1 = poseFactory.of(CBThreeTipHRConfig.PARK_CONTROL1_X, CBThreeTipHRConfig.PARK_CONTROL1_Y, 0);
    }

    private void syncStartPose() {
        refreshPoints();
        if (!startApplied
                || CBThreeTipHRConfig.START_X != appliedStartX
                || CBThreeTipHRConfig.START_Y != appliedStartY
                || CBThreeTipHRConfig.START_HEADING_DEG != appliedStartHeadingDeg) {
            follower.setPose(start);
            follower.update();
            blackboard.put(RobotBlackboard.LAST_AUTO_POSE, start);
            appliedStartX = CBThreeTipHRConfig.START_X;
            appliedStartY = CBThreeTipHRConfig.START_Y;
            appliedStartHeadingDeg = CBThreeTipHRConfig.START_HEADING_DEG;
            startApplied = true;
        }
    }

    private double msSincePlay() {
        return (System.nanoTime() - playNanos) / 1.0e6;
    }

    private static double firstShotAtMs() {
        return Math.max(0.0, CBThreeTipHRConfig.WAIT_AT_START_MS);
    }

    public Command autoRoutine() {
        final double firstShotAtMs = firstShotAtMs();
        return inOrder(
                instant(() -> follower.hold(start)),
                waitUntilReadyToShoot(start, firstShotAtMs,
                        CBThreeTipHRConfig.FIRST_SHOT_READY_TIMEOUT_MS),
                mark("shot 1"),
                feedBalls(),
                nextShotAt(ShotSpot.SECOND),
                flowerDown(),
                runIntakeAndTransfer(),
                mark("to flower"),
                driveInto(pathToFlower(), pathToWall(), wall,
                        CBThreeTipHRConfig.JOIN_FLOWER_PATHS),
                mark("at flower wall"),
                waitMs(CBThreeTipHRConfig.WAIT_AT_WALL_MS),
                mark("leaves flower"),
                parallel(
                        driveToShot(pathFlowerToShoot(), shoot),
                        inOrder(waitMs(CBThreeTipHRConfig.FLOWER_UP_DELAY_MS), flowerUp())
                ),
                mark("back at shoot place"),
                waitUntilReadyToShoot(shoot, 0.0, CBThreeTipHRConfig.SHOT_READY_TIMEOUT_MS),
                mark("shot 2"),
                feedBalls(),
                nextShotAt(ShotSpot.THIRD),
                runIntakeAndTransfer(),
                mark("to corner"),
                driveInto(pathToCorner(), pathIntoCorner(), corner,
                        CBThreeTipHRConfig.JOIN_CORNER_PATHS),
                mark("in corner"),
                waitMs(CBThreeTipHRConfig.WAIT_AT_CORNER_MS),
                mark("leaves corner"),
                driveToShot(pathCornerToShoot(), shoot),
                mark("back at shoot place"),
                waitUntilReadyToShoot(shoot, 0.0, CBThreeTipHRConfig.SHOT_READY_TIMEOUT_MS),
                mark("shot 3"),
                feedBalls(),
                parkIfTimeLeft()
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

    private Command mark(String step) {
        return instant(() -> noteStep(step));
    }

    private void noteStep(String step) {
        RobotLog.ii(LOG_TAG, "Step '%s' at %.2f s after Play", step, msSincePlay() / 1000.0);
    }

    private Command parkIfTimeLeft() {
        final Path toPark = pathToPark();
        final boolean[] driving = {false};
        return Command.build()
                .setStart(() -> {
                    double leftMs = AUTO_LENGTH_MS - msSincePlay();
                    driving[0] = !CBThreeTipHRConfig.SKIP_PARK_IF_LATE
                            || leftMs >= CBThreeTipHRConfig.PARK_NEEDS_MS;
                    if (driving[0]) {
                        noteStep("to park");
                        startPath(toPark);
                    } else {
                        noteStep("park skipped");
                        parkNote = String.format("skipped: %s, the drive needs %.2f s",
                                leftMs > 0.0
                                        ? String.format("%.2f s left", leftMs / 1000.0)
                                        : "the 30 s are over",
                                CBThreeTipHRConfig.PARK_NEEDS_MS / 1000.0);
                        RobotLog.ii(LOG_TAG, "Park %s", parkNote);
                    }
                })
                .setDone(() -> !driving[0] || pathFinished() || robotStuck())
                .setEnd(endCondition -> {
                    if (driving[0] && endCondition == EndCondition.NATURALLY) {
                        noteStep("parked");
                    }
                });
    }

    private Command driveInto(Path approach, Path lastBit, Pose endPose, boolean joined) {
        if (joined) {
            return driveTo(Paths.path(approach, lastBit), endPose);
        }
        return inOrder(followPath(approach), driveTo(lastBit, endPose));
    }

    private Command followPath(Path path) {
        return Command.build()
                .setStart(() -> startPath(path))
                .setDone(() -> pathFinished() || robotStuck());
    }

    private Command driveTo(Path path, Pose endPose) {
        return Command.build()
                .setStart(() -> startPath(path))
                .setDone(() -> pathFinished() || stoppedCloseTo(endPose) || robotStuck());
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
        double stuckMs = CBThreeTipHRConfig.PATH_STUCK_MS;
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
        RobotLog.ww(LOG_TAG, "Robot stuck at %s, %.1f in before the end of its path:"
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

    private void applyTurretSetting() {
        TurretSubsystem.TurretMode wanted = CBThreeTipHRConfig.TURRET_ON
                ? TurretSubsystem.TurretMode.HOME : TurretSubsystem.TurretMode.DISABLED;
        if (turret.getMode() != wanted) {
            turret.setMode(wanted);
        }
        turret.setHomeAngle(Math.toRadians(nextShot.turretDeg()));
    }

    private void freezeTurretOnAngle() {
        turret.setShotFreeze(turretOnAngle());
    }

    private boolean turretOnAngle() {
        if (turret.hasEncoderFault() || turret.getMode() != TurretSubsystem.TurretMode.HOME) {
            return true;
        }
        return turret.isOnTarget();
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

    private boolean stoppedCloseTo(Pose endPose) {
        Pose pose = follower.pose();
        double inchesAway = Math.hypot(endPose.x() - pose.x(), endPose.y() - pose.y());
        return inchesAway <= CBThreeTipHRConfig.SHOT_ARRIVE_DISTANCE_IN
                && follower.velocity().linSpeed() <= CBThreeTipHRConfig.SHOT_MAX_SPEED_IN_PER_S;
    }

    private Command waitUntilReadyToShoot(Pose shotPose, double notBeforeMs, double timeoutMs) {
        return Command.build()
                .setStart(() -> {
                    readyWaitStartNanos = System.nanoTime();
                    robotStill = false;
                })
                .setDone(() -> readyOrTimedOut(shotPose, notBeforeMs, timeoutMs));
    }

    private boolean readyOrTimedOut(Pose shotPose, double notBeforeMs, double timeoutMs) {
        long now = System.nanoTime();
        String waitingFor = robotNotStill(shotPose);
        if (!waitingFor.isEmpty()) {
            robotStill = false;
        } else if (!robotStill) {
            robotStill = true;
            robotStillSinceNanos = now;
        }
        double sincePlayMs = (now - playNanos) / 1.0e6;
        if (sincePlayMs < notBeforeMs) {
            return false;
        }
        if (robotStill
                && (now - robotStillSinceNanos) / 1.0e6 < CBThreeTipHRConfig.SHOT_SETTLE_MS) {
            waitingFor = "robot to stay still";
        }
        if (!turretOnAngle()) {
            waitingFor += " turret";
        }
        if (!outtake.atSpeed()) {
            waitingFor += " flywheels";
        }
        waitingFor = waitingFor.trim();
        double waitedMs = Math.min((now - readyWaitStartNanos) / 1.0e6,
                sincePlayMs - notBeforeMs);
        if (!waitingFor.isEmpty() && waitedMs < timeoutMs) {
            return false;
        }
        noteShot(shotPose, waitedMs, waitingFor);
        return true;
    }

    private String robotNotStill(Pose shotPose) {
        StringBuilder text = new StringBuilder();
        double headingOffDeg = headingOffDegrees(shotPose);
        if (Math.abs(headingOffDeg) > CBThreeTipHRConfig.SHOT_HEADING_TOLERANCE_DEG) {
            text.append(String.format("robot heading (%.1f deg off) ", headingOffDeg));
        }
        double speed = follower.velocity().linSpeed();
        if (speed > CBThreeTipHRConfig.SHOT_MAX_SPEED_IN_PER_S) {
            text.append(String.format("robot to stop (%.1f in/s) ", speed));
        }
        double turnDegPerSec = Math.toDegrees(follower.velocity().omega);
        if (Math.abs(turnDegPerSec) > CBThreeTipHRConfig.SHOT_MAX_TURN_DEG_PER_S) {
            text.append(String.format("robot to stop turning (%.0f deg/s) ", turnDegPerSec));
        }
        return text.toString().trim();
    }

    private double headingOffDegrees(Pose shotPose) {
        return Math.toDegrees(
                Angle.normalizeSigned(follower.pose().heading() - shotPose.heading()));
    }

    private void noteShot(Pose shotPose, double waitedMs, String waitingFor) {
        String turretText = String.format("turret %.1f (wanted %.1f)",
                turret.getCurrentAngleDegrees(), nextShot.turretDeg());
        if (turret.hasEncoderFault()) {
            turretText += " TURRET STOPPED: ENCODER FAULT";
        } else if (turret.getMode() != TurretSubsystem.TurretMode.HOME) {
            turretText += " TURRET OFF";
        }
        Pose pose = follower.pose();
        String note = String.format("%s after %.0f ms. Heading %.1f deg off, %.1f in from the"
                        + " shoot place, %s, RPM %.0f / %.0f (wanted %.0f)",
                waitingFor.isEmpty() ? "ready" : "NOT READY (" + waitingFor + ")",
                waitedMs, headingOffDegrees(shotPose),
                Math.hypot(shotPose.x() - pose.x(), shotPose.y() - pose.y()), turretText,
                outtake.getLeftRpm(), outtake.getRightRpm(), nextShot.rpm());
        shotNotes[nextShot.ordinal()] = note;
        RobotLog.ii(LOG_TAG, "Shot %s: %s", nextShot, note);
    }

    public Command feedBalls() {
        return inOrder(
                instant(() -> {
                    freezeTurretOnAngle();
                    outtake.setGateOpen(true);
                    intake.intake();
                    intake.transfer();
                }),
                waitMs(CBThreeTipHRConfig.SHOOT_FEED_TIME_MS),
                instant(() -> {
                    intake.stopIntake();
                    intake.stopTransfer();
                    outtake.setGateOpen(false);
                    turret.setShotFreeze(false);
                })
        );
    }

    private Command nextShotAt(ShotSpot spot) {
        return instant(() -> {
            nextShot = spot;
            applyTurretSetting();
            setShooterTarget();
        });
    }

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
        syncStartPose();

        turret = new TurretSubsystem(hardwareMap);
        applyTurretSetting();

        if (CBThreeTipHRConfig.BULK_READS) {
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            }
        }

        while (opModeInInit()) {
            turret.resetAngle();
            int turretZeroTicks = turret.getZeroOffsetTicks();
            if (isStopRequested()) {
                break;
            }
            blackboard.put(RobotBlackboard.LAST_AUTO_TURRET_ZERO_TICKS, turretZeroTicks);
            syncStartPose();
            flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP);

            telemetry.addLine("CB_3TIP_HR ready");
            telemetry.addData("Start X / Y / Heading", "%.1f in / %.1f in / %.1f deg",
                    CBThreeTipHRConfig.START_X, CBThreeTipHRConfig.START_Y,
                    CBThreeTipHRConfig.START_HEADING_DEG);
            if (firstShotAtMs() > 0.0) {
                telemetry.addData("Wait at the start", "first shot %.1f s after Play",
                        firstShotAtMs() / 1000.0);
            }
            if (!CBThreeTipHRConfig.TURRET_ON) {
                telemetry.addLine("Turret: OFF in this auto (TURRET_ON = false)");
            }
            telemetry.addLine("Point the turret STRAIGHT FORWARD (same way as the robot)."
                    + " Its zero is taken when you press Play.");
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) {
            return;
        }
        playNanos = System.nanoTime();
        syncStartPose();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            FieldDrawing.draw(follower.pose(), turret);
            if (!isStopRequested()) {
                blackboard.put(RobotBlackboard.LAST_AUTO_POSE, follower.pose());
                applyTurretSetting();
                turret.update(follower.pose());
                setShooterTarget();
            }
            Scheduler.execute();
            intake.update();
            outtake.update();

            Pose pose = follower.pose();
            telemetry.addData("Time since Play", "%.1f s", msSincePlay() / 1000.0);
            telemetry.addData("Pose", "x %.1f in, y %.1f in, heading %.1f deg",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
            telemetry.addData("Next shot", "%s: %.0f RPM", nextShot, nextShot.rpm());
            telemetry.addData("Outtake RPM (L/R)", "%.0f / %.0f (atSpeed=%b)",
                    outtake.getLeftRpm(), outtake.getRightRpm(), outtake.atSpeed());
            if (CBThreeTipHRConfig.TURRET_ON) {
                telemetry.addData("Turret", "%.1f deg on robot (wanted %.1f)",
                        turret.getCurrentAngleDegrees(), nextShot.turretDeg());
            } else {
                telemetry.addData("Turret", "OFF (TURRET_ON = false)");
            }
            if (turret.hasEncoderFault()) {
                telemetry.addLine("!! TURRET STOPPED: ENCODER FAULT");
            }
            for (ShotSpot spot : SHOT_SPOTS) {
                if (shotNotes[spot.ordinal()] != null) {
                    telemetry.addData("Shot " + spot, shotNotes[spot.ordinal()]);
                }
            }
            if (!parkNote.isEmpty()) {
                telemetry.addData("Park", parkNote);
            }
            if (!stuckNotes.isEmpty()) {
                telemetry.addData("STUCK: path ended early at", stuckNotes);
            }
            telemetry.update();
        }
        follower.stop();
        outtake.stop();
        flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP);
        turret.stop();
    }

    private Path fastLeg(Path path, Pose from, Pose to, boolean tailFirst, boolean clockwise) {
        if (!CBThreeTipHRConfig.FAST_HEADINGS) {
            return evenTurn(path, from, to, clockwise);
        }
        Curve curve = path.curve;
        double turnIn = Range.clip(CBThreeTipHRConfig.FAST_TURN_IN_FRACTION, 0.02, 0.45);
        double turnOut = Range.clip(CBThreeTipHRConfig.FAST_TURN_OUT_FRACTION, 0.02, 0.45);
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

    public Path pathToFlower() {
        return fastLeg(Paths.line(start, flower), start, flower, false, false);
    }

    public Path pathToWall() {
        return Paths.line(flower, wall).linear(flower, wall);
    }

    public Path pathFlowerToShoot() {
        return fastLeg(Paths.curve(wall, flowerBackControl1, shoot), wall, shoot, true, true);
    }

    public Path pathToCorner() {
        return fastLeg(Paths.curve(shoot, cornerControl1, cornerApproach), shoot, cornerApproach,
                false, false);
    }

    public Path pathIntoCorner() {
        return Paths.line(cornerApproach, corner).linear(cornerApproach, corner);
    }

    public Path pathCornerToShoot() {
        return fastLeg(Paths.curve(corner, cornerBackControl1, shoot), corner, shoot, true, true);
    }

    public Path pathToPark() {
        return fastLeg(Paths.curve(shoot, parkControl1, park), shoot, park, false, false);
    }
}
