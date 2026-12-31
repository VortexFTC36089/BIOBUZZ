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

/**
 * CB_3TIP_HR: the combined 3 tip auto, the one that runs next to the alliance partner's auto.
 * It is built like {@link Auto_3TIP_HR}: the same check before a shot, the same feeding, path
 * following and stuck check. What is different is the path and two long waits.
 *
 * <p>Order: wait at the start position, strafe to the shoot place, wait there, shoot the
 * preloads, drive into the corner with the intake and transfer running, drive back and shoot
 * those balls, park. All points, shot values and waits are in {@link CBThreeTipHRConfig}
 * (Panels).
 *
 * <p>The park comes last and is the first thing to go when time is short: the drive to the
 * park place is only started when it still fits into the 30 s of the autonomous
 * ({@link #parkIfTimeLeft()}).
 *
 * <p>Both waits are measured on one clock that starts at Play ({@link #msSincePlay()}), so
 * the first shot starts at the same moment of the autonomous in every run, however long the
 * drive to the shoot place took. The flywheels run from Play on and the robot stands at the
 * shoot place long before that moment, so the gate opens in the loop the wait ends.
 *
 * <p>The turret does not aim at the hive in this auto. It holds one angle on the robot from
 * Play to the end ({@link CBThreeTipHRConfig#TURRET_DEG}, straight forward), or is turned off
 * ({@link CBThreeTipHRConfig#TURRET_ON}). The shots are aimed by the heading of the robot.
 *
 * <p>The gate stays closed until the robot is ready to shoot, because balls leave the moment
 * it opens: the robot stands still at the heading of the shoot place, the turret is on its
 * angle and both flywheels are at speed ({@link #waitUntilReadyToShoot}). Then the gate opens
 * and the intake and transfer feed the balls ({@link #feedBalls()}).
 *
 * <p>A path ends when Pedro has finished it. It also ends when the robot has stopped moving
 * on the way, because it is pushing against something ({@link #robotStuck()}): the routine
 * then goes on from where the robot is instead of waiting there until the autonomous is over.
 */
@Autonomous(name = "CB_3TIP_HR", group = "Autonomous",
        preselectTeleOp = RobotConstants.OpModeNames.TELEOP_AFTER_AUTO)
public class Auto_CB_3TIP_HR extends LinearOpMode {

    /** Tag of this auto's lines in the robot log. */
    private static final String LOG_TAG = "CB_3TIP_HR";

    /**
     * How long the autonomous is, milliseconds. The Driver Station stops this OpMode then. Its
     * 30 seconds start with the press on Play, a few hundredths of a second before this OpMode
     * sees it, so on the clock of this OpMode ({@link #msSincePlay()}) the end comes that
     * little bit earlier.
     */
    private static final double AUTO_LENGTH_MS = 30_000.0;

    /** The two shots of this auto. Both are taken from the shoot place. */
    private enum ShotSpot {
        /** The preloads. */
        FIRST,
        /** The balls from the corner. */
        SECOND;

        /** Turret angle on the robot, degrees: 0 = straight forward, + = left. */
        double turretDeg() {
            return CBThreeTipHRConfig.TURRET_DEG;
        }

        double rpm() {
            return this == FIRST
                    ? CBThreeTipHRConfig.FIRST_SHOT_RPM : CBThreeTipHRConfig.SECOND_SHOT_RPM;
        }

        double p() {
            return this == FIRST
                    ? CBThreeTipHRConfig.FIRST_SHOT_P : CBThreeTipHRConfig.SECOND_SHOT_P;
        }
    }

    private static final ShotSpot[] SHOT_SPOTS = ShotSpot.values();

    /**
     * The next shot. From Play on the flywheels run at its RPM and P; it moves to the second
     * shot right after the first, so the flywheels have its speed when the robot is back.
     */
    private ShotSpot nextShot = ShotSpot.FIRST;

    private Follower follower;
    private IntakeSubsystem intake;
    private OuttakeSubsystem outtake;
    private TurretSubsystem turret;
    private Servo flowerServo;

    /** When Play was pressed, as System.nanoTime(). Both waits are counted from here. */
    private long playNanos;

    // The wait before a shot (see waitUntilReadyToShoot): when it started, and since when
    // the robot has stood still without a break. Times are System.nanoTime().
    private long readyWaitStartNanos;
    private boolean robotStill;
    private long robotStillSinceNanos;

    /** For telemetry: what each shot did, by ShotSpot (null until that shot). */
    private final String[] shotNotes = new String[SHOT_SPOTS.length];

    /** For telemetry: when each step of the routine began, in seconds since Play. */
    private String stepTimes = "";

    /** For telemetry: why the park was skipped (empty: it was not skipped). */
    private String parkNote = "";

    /** A robot that stays within this many inches of one place is not moving. */
    private static final double STUCK_MOVE_IN = 0.5;
    /** A robot that stays within this many degrees of one heading is not turning. */
    private static final double STUCK_TURN_DEG = 3.0;

    // The watch for a robot that is stuck on a path (see robotStuck): the pose it last moved
    // away from, and when it got there. Time is System.nanoTime().
    private boolean stuckWatchStarted;
    private double stuckWatchX;
    private double stuckWatchY;
    private double stuckWatchHeading;
    private long stuckWatchSinceNanos;
    /** True once the path now being followed was ended because the robot was stuck. */
    private boolean stuckOnThisPath;
    /** For telemetry: where paths were ended because the robot was stuck (empty: nowhere). */
    private String stuckNotes = "";

    // For telemetry: how long the loops of the autonomous take. Time is System.nanoTime().
    private long lastLoopNanos;
    private int loopCount;
    private double loopMsTotal;
    private double longestLoopMs;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // The path points. They come from CBThreeTipHRConfig (editable in Panels) and are rebuilt
    // by refreshPoints() while waiting for Play and when Play is pressed, so they are not
    // final. Control points only use X and Y (a Bezier control point has no heading).
    private Pose start;
    private Pose shoot;
    private Pose corner;
    private Pose cornerControl1;
    private Pose backControl1;
    private Pose park;
    private Pose parkControl1;

    // The start pose last given to the follower, so an edit of it can be detected.
    private boolean startApplied = false;
    private double appliedStartX;
    private double appliedStartY;
    private double appliedStartHeadingDeg;

    /** Rebuilds every point from the live values in {@link CBThreeTipHRConfig}. */
    private void refreshPoints() {
        start = poseFactory.of(CBThreeTipHRConfig.START_X, CBThreeTipHRConfig.START_Y, CBThreeTipHRConfig.START_HEADING_DEG);
        shoot = poseFactory.of(CBThreeTipHRConfig.SHOOT_X, CBThreeTipHRConfig.SHOOT_Y, CBThreeTipHRConfig.SHOOT_HEADING_DEG);
        corner = poseFactory.of(CBThreeTipHRConfig.CORNER_X, CBThreeTipHRConfig.CORNER_Y, CBThreeTipHRConfig.CORNER_HEADING_DEG);
        cornerControl1 = poseFactory.of(CBThreeTipHRConfig.CORNER_CONTROL1_X, CBThreeTipHRConfig.CORNER_CONTROL1_Y, 0);
        backControl1 = poseFactory.of(CBThreeTipHRConfig.BACK_CONTROL1_X, CBThreeTipHRConfig.BACK_CONTROL1_Y, 0);
        park = poseFactory.of(CBThreeTipHRConfig.PARK_X, CBThreeTipHRConfig.PARK_Y, CBThreeTipHRConfig.PARK_HEADING_DEG);
        parkControl1 = poseFactory.of(CBThreeTipHRConfig.PARK_CONTROL1_X, CBThreeTipHRConfig.PARK_CONTROL1_Y, 0);
    }

    /**
     * Re-reads the points from Panels and, the first time and whenever the START values were
     * edited, gives the follower (and the TeleOp hand-off) the new start pose. The follower is
     * only touched when the start changed, not on every loop.
     */
    private void syncStartPose() {
        refreshPoints();
        if (!startApplied
                || CBThreeTipHRConfig.START_X != appliedStartX
                || CBThreeTipHRConfig.START_Y != appliedStartY
                || CBThreeTipHRConfig.START_HEADING_DEG != appliedStartHeadingDeg) {
            follower.setPose(start);
            follower.update();
            // Hand-off to TeleOp starts at the auto start pose, in case auto is
            // stopped before it ever moves.
            blackboard.put(RobotBlackboard.LAST_AUTO_POSE, start);
            appliedStartX = CBThreeTipHRConfig.START_X;
            appliedStartY = CBThreeTipHRConfig.START_Y;
            appliedStartHeadingDeg = CBThreeTipHRConfig.START_HEADING_DEG;
            startApplied = true;
        }
    }

    /** @return milliseconds since Play was pressed */
    private double msSincePlay() {
        return (System.nanoTime() - playNanos) / 1.0e6;
    }

    /** @return milliseconds after Play at which the robot leaves the start position */
    private static double leaveStartAtMs() {
        return Math.max(0.0, CBThreeTipHRConfig.WAIT_AT_START_MS);
    }

    /** @return milliseconds after Play at which the first shot may start */
    private static double firstShotAtMs() {
        return leaveStartAtMs() + Math.max(0.0, CBThreeTipHRConfig.WAIT_AT_SHOOT_MS);
    }

    // Autonomous routine. Everything after the wait at the shoot place is time that counts:
    // nothing there waits that does not have to.
    public Command autoRoutine() {
        // Both times are fixed when Play is pressed.
        final double leaveStartAtMs = leaveStartAtMs();
        final double firstShotAtMs = firstShotAtMs();
        return inOrder(
                // Wait at the start position. The robot holds its place meanwhile, in case
                // it is bumped.
                instant(() -> follower.hold(start)),
                waitUntilSincePlay(leaveStartAtMs),
                // Strafe to the shoot place and hold it.
                mark("leaves start"),
                driveToShot(pathToShoot(), shoot),
                mark("at shoot place"),
                // Wait there. The check of "ready to shoot" runs through the whole wait, so
                // the gate opens in the loop the wait ends.
                waitUntilReadyToShoot(shoot, firstShotAtMs,
                        CBThreeTipHRConfig.SHOT_READY_TIMEOUT_MS),
                mark("shot 1"),
                feedBalls(),
                nextShotAt(ShotSpot.SECOND),
                // Into the corner, intake leading, with the intake and transfer running.
                runIntakeAndTransfer(),
                mark("to corner"),
                driveTo(pathToCorner(), corner),
                mark("in corner"),
                waitMs(CBThreeTipHRConfig.WAIT_AT_CORNER_MS),
                // Back to the shoot place and shoot once the robot is ready. The intake and
                // transfer keep running against the closed gate until the shot.
                mark("leaves corner"),
                driveToShot(pathBackToShoot(), shoot),
                mark("back at shoot place"),
                waitUntilReadyToShoot(shoot, 0.0, CBThreeTipHRConfig.SHOT_READY_TIMEOUT_MS),
                mark("shot 2"),
                feedBalls(),
                // Park, if the drive there still fits into the autonomous.
                parkIfTimeLeft()
        );
    }

    /**
     * Runs commands one after another, like Ivy's {@code sequential(...)}, but without losing
     * a loop between them.
     *
     * <p>Ivy's sequential does one thing per loop: when the command it is on has finished, it
     * ends it and starts the next one, and that is all for that loop. So every command that is
     * done at once (start the intake, set the next shot) costs a whole loop in which the robot
     * just waits, and so does the end of every group inside it. Here a finished command is
     * ended and the next one started in the same loop, again and again, until one is reached
     * that still has work to do.
     *
     * @param steps the commands, in the order they run
     */
    private static Command inOrder(Command... steps) {
        final int[] index = {0};
        // Ends every step that has finished and starts the one after it, all in this loop.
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
                    // Only when it is stopped from outside before the last step has finished:
                    // pass that on to the step that was running.
                    if (index[0] < steps.length) {
                        steps[index[0]].end(endCondition);
                        index[0] = steps.length;
                    }
                });
    }

    /** Waits until this many milliseconds have passed since Play. */
    private Command waitUntilSincePlay(double ms) {
        return Command.build().setDone(() -> msSincePlay() >= ms);
    }

    /**
     * Writes down when a step of the routine begins, for the "Step times" line on the Driver
     * Station and the robot log. In this auto the seconds after the long wait decide what
     * still fits in, and this is where to read how long each part really takes on the robot.
     * It takes no time itself.
     *
     * @param step a short name for what begins now
     */
    private Command mark(String step) {
        return instant(() -> noteStep(step));
    }

    /** Adds a step that begins now to the "Step times" line and to the robot log. */
    private void noteStep(String step) {
        double seconds = msSincePlay() / 1000.0;
        String entry = String.format("%s %.2f", step, seconds);
        stepTimes = stepTimes.isEmpty() ? entry : stepTimes + " | " + entry;
        RobotLog.ii(LOG_TAG, "Step '%s' at %.2f s after Play", step, seconds);
    }

    /**
     * The drive to the park place, made only when there is time for it.
     *
     * <p>The Driver Station stops the OpMode 30 s after Play. A robot that is still on its way
     * to the park place then is not parked: it just stands somewhere in the field. So with
     * {@link CBThreeTipHRConfig#SKIP_PARK_IF_LATE} the drive is only started when at least
     * {@link CBThreeTipHRConfig#PARK_NEEDS_MS} are left of the 30 s. With less the park is
     * skipped: the robot stays at the shoot place, which the follower is holding, and the
     * Driver Station shows a line "Park" that says so.
     *
     * <p>The time is checked once, when this command starts: right after the balls of the
     * second shot have been fed.
     *
     * <p>The path is ended like every other one: when Pedro has finished it, or when the robot
     * is stuck on the way ({@link #robotStuck()}). {@link #pathFinished()} is used for the
     * first, not Ivy's own follow command: that one waits for
     * {@code follower.atParametricEnd()}, which only turns true one loop after the path has
     * finished.
     */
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

    /**
     * Follows a path to a place where the robot then stands (the corner), and also counts it
     * as finished as soon as the robot has all but stopped within
     * {@link CBThreeTipHRConfig#SHOT_ARRIVE_DISTANCE_IN} of that place: the balls or the walls
     * of the corner can stop the robot just before Pedro's own end mark, and the wait that
     * comes next should start then, not half a second later. Like every path it also ends
     * when the robot is stuck on the way ({@link #robotStuck()}).
     *
     * <p>The follower is left alone at the end: it goes on to the end of the path, where it
     * holds the end point, so the robot keeps pushing into the corner during the wait.
     *
     * @param path    the path to follow
     * @param endPose the pose at the end of {@code path}
     */
    private Command driveTo(Path path, Pose endPose) {
        return Command.build()
                .setStart(() -> startPath(path))
                .setDone(() -> pathFinished() || stoppedCloseTo(endPose) || robotStuck());
    }

    /** Gives the follower a path to follow and starts the watch for a stuck robot again. */
    private void startPath(Path path) {
        follower.follow(path);
        stuckWatchStarted = false;
        stuckOnThisPath = false;
    }

    /**
     * @return true when the follower has no path left to follow: it has finished the path it
     *         was given (in this very loop, or earlier and it now holds the end point), or it
     *         was never given one
     */
    private boolean pathFinished() {
        return follower.currentSegment() == null;
    }

    /**
     * One check, run once per loop while a path is being followed, of whether the robot is
     * stuck on it.
     *
     * <p>Pedro only finishes a path when the robot is past 97.5 % of it. A robot that is held
     * back before that (it pushes against a wall, a ball or another robot, or its position is
     * a little off) would otherwise follow that path for the rest of the autonomous and never
     * get to the commands after it.
     *
     * @return true when the robot has stayed within {@link #STUCK_MOVE_IN} and
     *         {@link #STUCK_TURN_DEG} of one pose for {@link CBThreeTipHRConfig#PATH_STUCK_MS}
     *         since the path began or since it last moved
     */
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

    /** Starts both the intake and transfer motors. */
    public Command runIntakeAndTransfer() {
        return instant(() -> {
            intake.intake();
            intake.transfer();
        });
    }

    /**
     * Sets the turret as {@link CBThreeTipHRConfig} says: holding
     * {@link CBThreeTipHRConfig#TURRET_DEG} on the robot (HOME mode is "hold a fixed angle on
     * the robot"), or off, with no power on its servos. Read every loop, so a Panels edit
     * takes effect right away.
     */
    private void applyTurretSetting() {
        TurretSubsystem.TurretMode wanted = CBThreeTipHRConfig.TURRET_ON
                ? TurretSubsystem.TurretMode.HOME : TurretSubsystem.TurretMode.DISABLED;
        if (turret.getMode() != wanted) {
            turret.setMode(wanted);
        }
        turret.setHomeAngle(Math.toRadians(nextShot.turretDeg()));
    }

    /**
     * Holds the turret still for a shot (see {@link TurretSubsystem#setShotFreeze}), but only
     * if it is on its angle. If it is not (the wait for it ran out), it keeps turning there
     * while the balls leave, which is better than being held at the wrong angle.
     */
    private void freezeTurretOnAngle() {
        turret.setShotFreeze(turretOnAngle());
    }

    /**
     * @return true when a shot does not have to wait for the turret: it is on its angle, or
     *         there is no turret to wait for (turned off, or stopped by an encoder fault)
     */
    private boolean turretOnAngle() {
        if (turret.hasEncoderFault() || turret.getMode() != TurretSubsystem.TurretMode.HOME) {
            return true;
        }
        return turret.isOnTarget();
    }

    /**
     * Follows a path that ends at the shoot place, then holds the shot pose.
     *
     * <p>Pedro calls a path finished once the robot is past 97.5 % of it, and the robot
     * creeps over that mark with almost no power. So this also finishes as soon as the robot
     * has all but stopped within {@link CBThreeTipHRConfig#SHOT_ARRIVE_DISTANCE_IN} of the
     * shoot place, and, like every path, when the robot is stuck on the way
     * ({@link #robotStuck()}).
     *
     * <p>Either way the follower is then told to hold the shot pose. That is what turns the
     * robot to the heading of the shoot place: while a path is still being followed, the
     * heading it steers to is the one of a place a little before the end.
     *
     * @param path     the path to follow
     * @param shotPose the pose at the end of {@code path}
     */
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

    /** @return true when the robot has all but stopped close to the end of its path */
    private boolean stoppedCloseTo(Pose endPose) {
        Pose pose = follower.pose();
        double inchesAway = Math.hypot(endPose.x() - pose.x(), endPose.y() - pose.y());
        return inchesAway <= CBThreeTipHRConfig.SHOT_ARRIVE_DISTANCE_IN
                && follower.velocity().linSpeed() <= CBThreeTipHRConfig.SHOT_MAX_SPEED_IN_PER_S;
    }

    /**
     * Waits until a shot from {@code shotPose} can be fed. The gate stays closed meanwhile.
     * Ready is:
     * <ul>
     *   <li>at least {@code notBeforeMs} have passed since Play (the long wait of the first
     *       shot), and</li>
     *   <li>the robot has stood still at the shot heading for
     *       {@link CBThreeTipHRConfig#SHOT_SETTLE_MS} without a break ({@link #robotNotStill}),
     *       and</li>
     *   <li>right now the turret is on its angle and both flywheels are at speed. They are
     *       not asked to stay there for the settle time: both checks are steady by
     *       themselves, and a flywheel reading that flickers at the edge of its tolerance
     *       must not restart the wait.</li>
     * </ul>
     *
     * <p>The robot is watched from the start of this wait, also before {@code notBeforeMs}.
     * A robot that has stood at the shoot place through the long wait is therefore ready in
     * the very loop that wait ends, and the gate opens then.
     *
     * <p>It gives up {@code timeoutMs} after the shot was allowed to start, so a flywheel or
     * a turret that never gets there cannot stop the auto: the balls are then fed anyway.
     * Either way the result goes to the telemetry ({@link #noteShot}).
     *
     * @param shotPose    the pose the robot shoots from
     * @param notBeforeMs the shot does not start before this many milliseconds after Play;
     *                    0 for no such wait
     * @param timeoutMs   the longest the shot is held up after that
     */
    private Command waitUntilReadyToShoot(Pose shotPose, double notBeforeMs, double timeoutMs) {
        return Command.build()
                .setStart(() -> {
                    readyWaitStartNanos = System.nanoTime();
                    robotStill = false;
                })
                .setDone(() -> readyOrTimedOut(shotPose, notBeforeMs, timeoutMs));
    }

    /**
     * One check of {@link #waitUntilReadyToShoot}, run once per loop.
     *
     * @return true when the wait is over, because the robot is ready or the time is up
     */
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
        // How long the shot has been held up: since this wait began or since the shot was
        // allowed to start, whichever came later.
        double waitedMs = Math.min((now - readyWaitStartNanos) / 1.0e6,
                sincePlayMs - notBeforeMs);
        if (!waitingFor.isEmpty() && waitedMs < timeoutMs) {
            return false;
        }
        noteShot(shotPose, waitedMs, waitingFor);
        return true;
    }

    /**
     * @param shotPose the pose the robot shoots from
     * @return empty when the robot stands still at the heading of {@code shotPose} (see the
     *         SHOT_ values in {@link CBThreeTipHRConfig}); otherwise what is not there yet,
     *         as text for the telemetry
     */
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

    /** @return the robot heading minus the heading of {@code shotPose}, degrees, -180 to 180 */
    private double headingOffDegrees(Pose shotPose) {
        return Math.toDegrees(
                Angle.normalizeSigned(follower.pose().heading() - shotPose.heading()));
    }

    /**
     * Records what the robot looked like when the balls of a shot started to leave, for the
     * "Shot" lines on the Driver Station and the robot log (tag CB_3TIP_HR). Use it to tune
     * the shot: the heading and the turret angle the balls left with, and the flywheel speeds.
     *
     * @param shotPose   the pose the robot shoots from
     * @param waitedMs   how long the shot was held up waiting to be ready
     * @param waitingFor what it was still waiting for when the wait ran out, empty if it
     *                   was ready
     */
    private void noteShot(Pose shotPose, double waitedMs, String waitingFor) {
        String turretText = String.format("turret %.1f (wanted %.1f)",
                turret.getCurrentAngleDegrees(), nextShot.turretDeg());
        // A turret that is not being held is not waited for, so say so here: the shot can
        // be "ready" with the turret anywhere.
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

    /**
     * Feeds the balls at the shoot place: holds the turret still, opens the gate and runs the
     * intake and transfer for {@link CBThreeTipHRConfig#SHOOT_FEED_TIME_MS}, then stops them,
     * closes the gate and lets the turret move again. It does not wait for anything itself:
     * put {@link #waitUntilReadyToShoot} before it.
     */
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

    /**
     * Makes the given shot the next one: from now on the flywheels run at its RPM and P (see
     * the loop in {@link #runOpMode()}).
     */
    private Command nextShotAt(ShotSpot spot) {
        return instant(() -> {
            nextShot = spot;
            // Tell the turret and the flywheels now, not on the next loop. Until they know,
            // both still report "on angle" and "at speed" for the shot before, and a command
            // that runs later in this same loop must not mistake that for being ready.
            applyTurretSetting();
            setShooterTarget();
        });
    }

    /**
     * Sets the flywheels to the RPM and P of the next shot (see {@link ShotSpot}).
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
        // The flower ramp is not used in this auto. It is held up, its place for shooting.
        flowerServo = hardwareMap.get(Servo.class, RobotConstants.FlowerRamp.NAME);
        flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP);
        follower = Constants.create(hardwareMap);
        // Builds the points from Panels and gives the follower the start pose (and records it
        // as the TeleOp hand-off pose in case auto is stopped before it ever moves).
        syncStartPose();

        // Turret: built AFTER the follower, because its encoder is read through a
        // drive motor port (Turret.ENCODER_PORT). Its servos get no power before Play.
        turret = new TurretSubsystem(hardwareMap);
        applyTurretSetting();

        // Encoder reads: with this, one answer from a hub serves every encoder count and motor
        // speed that is read from it in a loop (the turret angle and both flywheel speeds),
        // instead of one question to the hub for each. A question takes a few milliseconds,
        // so every loop gets shorter. AUTO asks the hub again as soon as a value is read a
        // second time, so every loop still works with values read in that loop. The SDK turns
        // this off again by itself when the OpMode ends: TeleOp is not changed.
        if (CBThreeTipHRConfig.BULK_READS) {
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            }
        }

        // While waiting for Play, keep declaring "where the turret points now" as
        // straight forward, so the zero is the one at the moment Play is pressed.
        // TeleOp restores this zero, so it knows where the turret points after autonomous.
        while (opModeInInit()) {
            turret.resetAngle();
            int turretZeroTicks = turret.getZeroOffsetTicks();
            if (isStopRequested()) {
                // Stop interrupts the hub read and the SDK then returns 0 instead of
                // the real count. Keep the last good count.
                break;
            }
            blackboard.put(RobotBlackboard.LAST_AUTO_TURRET_ZERO_TICKS, turretZeroTicks);
            // Pick up path points edited in Panels (a changed start pose moves the follower).
            syncStartPose();
            flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP);

            telemetry.addLine("CB_3TIP_HR ready");
            telemetry.addData("Start X / Y / Heading", "%.1f in / %.1f in / %.1f deg",
                    CBThreeTipHRConfig.START_X, CBThreeTipHRConfig.START_Y,
                    CBThreeTipHRConfig.START_HEADING_DEG);
            telemetry.addData("Waits", "leaves the start %.1f s after Play, first shot %.1f s"
                            + " after Play, which leaves %.1f s of the 30 s for the rest",
                    leaveStartAtMs() / 1000.0, firstShotAtMs() / 1000.0,
                    Math.max(0.0, AUTO_LENGTH_MS - firstShotAtMs()) / 1000.0);
            if (CBThreeTipHRConfig.SKIP_PARK_IF_LATE) {
                telemetry.addData("Park", "only if %.1f s or more are left of the 30 s",
                        CBThreeTipHRConfig.PARK_NEEDS_MS / 1000.0);
            } else {
                telemetry.addData("Park", "always, however late it is");
            }
            telemetry.addLine("Path points and values: edit them in Panels (RobotConstants.CBThreeTipHRConfig) before Play.");
            if (CBThreeTipHRConfig.TURRET_ON) {
                telemetry.addData("Turret", "held at %.1f deg on the robot for the whole auto",
                        CBThreeTipHRConfig.TURRET_DEG);
            } else {
                telemetry.addLine("Turret: OFF in this auto (TURRET_ON = false)");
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
        // Play: both waits count from here.
        playNanos = System.nanoTime();
        // Final read of the Panels values: every path below is built from them right now.
        syncStartPose();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            noteLoopTime();
            follower.update();
            FieldDrawing.draw(follower.pose(), turret);
            // Save the latest pose every loop so TeleOp starts from wherever
            // autonomous ended, even if it is stopped early or times out.
            // A Stop can interrupt the Pinpoint read and return invalid values,
            // so do not overwrite the last good pose.
            if (!isStopRequested()) {
                blackboard.put(RobotBlackboard.LAST_AUTO_POSE, follower.pose());
                // The turret holds its angle and the flywheels run at the RPM of the next
                // shot throughout the auto, so both are there when the shot comes.
                applyTurretSetting();
                turret.update(follower.pose());
                setShooterTarget();
            }
            Scheduler.execute();
            // Apply whatever the commands requested this loop to the hardware.
            intake.update();
            outtake.update();

            double sincePlayMs = msSincePlay();
            telemetry.addData("Time since Play", "%.1f s", sincePlayMs / 1000.0);
            if (shotNotes[ShotSpot.FIRST.ordinal()] == null) {
                if (sincePlayMs < leaveStartAtMs()) {
                    telemetry.addData("Waiting at the start", "%.1f s left",
                            (leaveStartAtMs() - sincePlayMs) / 1000.0);
                }
                telemetry.addData("First shot in", "%.1f s",
                        Math.max(0.0, firstShotAtMs() - sincePlayMs) / 1000.0);
            }
            if (!stepTimes.isEmpty()) {
                telemetry.addData("Step times (s after Play)", stepTimes);
            }
            if (!parkNote.isEmpty()) {
                telemetry.addData("Park", parkNote);
            }
            turret.addTelemetry(telemetry);
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("Next shot", "%s: %.0f RPM, P %.4f, turret %s",
                    nextShot, nextShot.rpm(), nextShot.p(),
                    CBThreeTipHRConfig.TURRET_ON
                            ? String.format("%.1f deg", nextShot.turretDeg()) : "OFF");
            // One line per shot taken so far. They stay on the screen after the auto ends.
            for (ShotSpot spot : SHOT_SPOTS) {
                if (shotNotes[spot.ordinal()] != null) {
                    telemetry.addData("Shot " + spot, shotNotes[spot.ordinal()]);
                }
            }
            telemetry.addData("Outtake RPM (L/R)", "%.0f / %.0f (atSpeed=%b)",
                    outtake.getLeftRpm(), outtake.getRightRpm(), outtake.atSpeed());
            telemetry.addData("Outtake Gate", outtake.isGateOpen() ? "OPEN" : "CLOSED");
            if (!stuckNotes.isEmpty()) {
                telemetry.addData("STUCK: path ended early at", stuckNotes);
            }
            // Everything in this auto reacts once per loop, so a shorter loop is a faster and
            // more exact robot. This is also the number the simulator asks for as "Loop time".
            if (loopCount > 0) {
                telemetry.addData("Loop time", "%.0f ms on average, longest %.0f ms",
                        loopMsTotal / loopCount, longestLoopMs);
            }

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        follower.stop();
        outtake.stop();
        flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP);
        turret.stop();
    }

    /** Measures the loop that has just ended, for the "Loop time" line on the Driver Station. */
    private void noteLoopTime() {
        long now = System.nanoTime();
        if (lastLoopNanos != 0) {
            double loopMs = (now - lastLoopNanos) / 1.0e6;
            loopCount++;
            loopMsTotal += loopMs;
            longestLoopMs = Math.max(longestLoopMs, loopMs);
        }
        lastLoopNanos = now;
    }

    /**
     * Sets the heading of a leg for speed. A mecanum drive is fastest when the robot is lined
     * up with its direction of travel and slowest at an angle, so the robot turns to the
     * direction of travel over the first part of the path, stays lined up with the path through
     * the middle, and turns to the end heading over the last part. Each of the two turns is
     * made the shorter way round.
     *
     * <p>With {@link CBThreeTipHRConfig#FAST_HEADINGS} false it is an even turn from the start
     * heading to the end heading over the whole path ({@link #evenTurn}).
     *
     * @param path      the path, without a heading yet
     * @param from      pose at the start of the path (its heading is used)
     * @param to        pose at the end of the path (its heading is used)
     * @param tailFirst true drives with the back of the robot leading, false with the intake leading
     * @param clockwise which way round an even turn goes when it is half a turn
     */
    private Path fastLeg(Path path, Pose from, Pose to, boolean tailFirst, boolean clockwise) {
        if (!CBThreeTipHRConfig.FAST_HEADINGS) {
            return evenTurn(path, from, to, clockwise);
        }
        Curve curve = path.curve;
        double turnIn = Range.clip(CBThreeTipHRConfig.FAST_TURN_IN_FRACTION, 0.02, 0.45);
        double turnOut = Range.clip(CBThreeTipHRConfig.FAST_TURN_OUT_FRACTION, 0.02, 0.45);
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

    /**
     * Sets the heading of a path to an even turn from the start heading to the end heading,
     * the given way round.
     *
     * <p>Pedro's own {@code linear(from, to)} always takes the shorter way round. That is no
     * good for a half turn, where both ways are the same length: which way the robot turns is
     * then decided by the last digit of the arithmetic, and changing a heading by one degree
     * makes it turn the other way. Both ways to and from the corner are half turns.
     *
     * <p>A turn that is less than a quarter turn the short way is always made the short way,
     * whatever {@code clockwise} says: nobody wants most of a full turn there.
     *
     * @param path      the path, without a heading yet
     * @param from      pose at the start of the path (its heading is used)
     * @param to        pose at the end of the path (its heading is used)
     * @param clockwise true turns clockwise seen from above, false counterclockwise
     */
    private static Path evenTurn(Path path, Pose from, Pose to, boolean clockwise) {
        double shortWay = Angle.normalizeSigned(to.heading() - from.heading());
        if (Math.abs(shortWay) < Math.PI / 2.0) {
            return path.linear(from, to);
        }
        double startHeading = Angle.normalize(from.heading());
        // The turn counterclockwise, 0 to a full turn. Clockwise is the rest of the circle.
        double counterclockwise = Angle.normalize(to.heading() - from.heading());
        double turn = clockwise ? counterclockwise - 2.0 * Math.PI : counterclockwise;
        return path.heading((curve, t) -> Angle.normalize(startHeading + turn * t));
    }

    public Path pathToShoot() {
        // A strafe to the right with the heading kept. Turning to drive it nose first would
        // gain nothing: the robot waits at the shoot place anyway.
        return Paths.line(start, shoot).linear(start, shoot);
    }

    public Path pathToCorner() {
        // Nose first: the intake leads into the corner. The half turn (heading 90 to 270) goes
        // counterclockwise, the way the path itself bends.
        return fastLeg(Paths.curve(shoot, cornerControl1, corner), shoot, corner, false, false);
    }

    public Path pathBackToShoot() {
        // Tail first: the robot leaves the corner backwards. The half turn back goes clockwise.
        return fastLeg(Paths.curve(corner, backControl1, shoot), corner, shoot, true, true);
    }

    public Path pathToPark() {
        // Nose first to the park place.
        return fastLeg(Paths.curve(shoot, parkControl1, park), shoot, park, false, false);
    }
}
