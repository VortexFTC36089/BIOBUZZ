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

/**
 * 3TIP_HR: {@link Auto2TipTurret} with a new path. The mechanisms and waits are the same; the
 * differences are the start position, one curve from the top flower to the left flower, and
 * after the left flower a shot at the BOTTOM_ANGLE_SHOOT place, a pick-up along the left wall,
 * a second shot from the same place and a park.
 *
 * <p>All points, shot values and waits are in {@link ThreeTipHRConfig} (Panels).
 *
 * <p>The turret does not aim at the hive by itself in this auto. Every shot spot has its own
 * turret angle on the robot, next to its RPM and P, and the turret turns to the angle of the
 * next spot as soon as the shot before it ends ({@link #nextShotAt}).
 *
 * <p>The gate stays closed until the robot is ready to shoot, because balls leave the moment
 * it opens. At the start and at points 3, 8 and 10 "ready" is: the robot stands still at the
 * heading of the shot point, the turret is on its angle and both flywheels are at speed
 * ({@link #waitUntilReadyToShoot}). Then the gate opens and the intake and transfer feed the
 * balls ({@link #feedBalls()}). At point 5 the gate opens once the turret is on its angle and
 * the balls are fed as the robot collects them.
 *
 * <p>A path ends when Pedro has finished it. It also ends when the robot has stopped moving
 * on the way, because it is pushing against something ({@link #robotStuck()}): the routine
 * then goes on from where the robot is instead of waiting there until the autonomous is over.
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
     * True uses the turret during the autonomous. Point it straight forward before Play:
     * that is where its zero is taken, and every turret angle of this auto counts from it.
     */
    private static final boolean TURRET_ENABLED = true;

    /**
     * The shot spots of this auto. Each has its own flywheel RPM, P and turret angle in
     * Panels.
     */
    private enum ShotSpot {
        START, POINT3, POINT5, POINT8, POINT10;

        /** Turret angle on the robot, degrees: 0 = straight forward, + = left. */
        double turretDeg() {
            switch (this) {
                case START: return ThreeTipHRConfig.FIRST_SHOT_TURRET_DEG;
                case POINT3: return ThreeTipHRConfig.POINT3_TURRET_DEG;
                case POINT5: return ThreeTipHRConfig.POINT5_TURRET_DEG;
                case POINT8: return ThreeTipHRConfig.POINT8_TURRET_DEG;
                default: return ThreeTipHRConfig.POINT10_TURRET_DEG;
            }
        }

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

    private static final ShotSpot[] SHOT_SPOTS = ShotSpot.values();

    /**
     * The next shot spot. From Play on the flywheels run at its RPM and P and the turret holds
     * its angle; it moves to the next spot right after each shot, so the flywheels and the
     * turret get there during the drive.
     */
    private ShotSpot nextShot = ShotSpot.START;

    private Follower follower;
    private IntakeSubsystem intake;
    private OuttakeSubsystem outtake;
    private TurretSubsystem turret;
    private Servo flowerServo;

    // The wait before a shot (see waitUntilReadyToShoot): when it started, and since when
    // the robot has stood still without a break. Times are System.nanoTime().
    private long readyWaitStartNanos;
    private boolean robotStill;
    private long robotStillSinceNanos;

    /** For telemetry: what each shot did, by ShotSpot (null until that shot). */
    private final String[] shotNotes = new String[SHOT_SPOTS.length];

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
        return inOrder(
                // First shot from the start position. The robot does not face the hive there
                // (it is left of it, heading 90): the turret turns to the start angle.
                shootAtStart(),
                nextShotAt(ShotSpot.POINT3),
                runIntakeAndTransfer(),
                // Curve to point 1, then into the corner (point 2) to pick those balls.
                driveIntoCorner(),
                waitMs(ThreeTipHRConfig.WAIT_AFTER_INTAKE_START_MS),
                // To point 3 (the TOP_ANGLE_SHOOT place) and shoot once the robot is ready.
                stopIntakeAndTransfer(),
                driveToShot(path3(), point3),
                shootWhenReady(point3),
                nextShotAt(ShotSpot.POINT5),
                // Top flower: ramp down, intake and transfer running, to point 4, then point 5.
                flowerDown(),
                runIntakeAndTransfer(),
                followPath(path4()),
                // The turret comes from the point 3 angle, almost half a turn away. The gate
                // stays closed until it is there, so no ball leaves while it still swings.
                waitForTurret(),
                instant(() -> outtake.setGateOpen(true)),
                runIntakeAndTransfer(),
                followPath(path5()),
                // At point 5 the gate is open and the intake and transfer feed the balls as
                // they come in. Hold the turret still while they leave.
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
                // One curve from the top flower to the left flower (point 6). The ramp goes up
                // once the robot has backed away from the top flower.
                parallel(
                        followPath(path6()),
                        inOrder(waitMs(ThreeTipHRConfig.FLOWER_UP_DELAY_MS), flowerUp())
                ),
                // At point 6 the ramp goes down and the intake runs.
                flowerDown(),
                runIntakeAndTransfer(),
                // Into the wall (point 7) and wait there.
                followPath(path7()),
                waitMs(ThreeTipHRConfig.WAIT_AT_WALL_MS),
                // To point 8 (the BOTTOM_ANGLE_SHOOT place) and shoot once the robot is ready.
                // The ramp goes up once the robot has backed away from the left flower. The
                // intake and transfer keep running against the closed gate until the shot.
                parallel(
                        driveToShot(path8(), point8),
                        inOrder(waitMs(ThreeTipHRConfig.FLOWER_UP_DELAY_MS), flowerUp())
                ),
                shootWhenReady(point8),
                nextShotAt(ShotSpot.POINT10),
                // Intake up the left wall to point 9, wait there, then back to shoot.
                runIntakeAndTransfer(),
                followPath(path9()),
                waitMs(ThreeTipHRConfig.WAIT_AT_POINT9_MS),
                driveToShot(path10(), point10),
                shootWhenReady(point10),
                // Park.
                followPath(path11())
        );
    }

    /**
     * Runs commands one after another, like Ivy's {@code sequential(...)}, but without losing
     * a loop between them.
     *
     * <p>Ivy's sequential does one thing per loop: when the command it is on has finished, it
     * ends it and starts the next one, and that is all for that loop. So every command that is
     * done at once (start the intake, move the ramp, set the next shot spot) costs a whole
     * loop in which the robot just waits, and so does the end of every group inside it. This
     * routine has about 30 of those. Here a finished command is ended and the next one started
     * in the same loop, again and again, until one is reached that still has work to do.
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

    /**
     * Path 1 (the curve to point 1) and path 2 (the last 3 inches into the corner).
     *
     * <p>With {@link ThreeTipHRConfig#JOIN_PATHS_1_AND_2} they are followed as one path: the
     * robot goes through point 1 without stopping and brakes once, for point 2. Without it
     * they are two paths, and the robot brakes to a stop at point 1 before the last 3 inches.
     */
    private Command driveIntoCorner() {
        if (ThreeTipHRConfig.JOIN_PATHS_1_AND_2) {
            return followPath(Paths.path(path1(), path2()));
        }
        return inOrder(followPath(path1()), followPath(path2()));
    }

    /**
     * Follows a path until the follower has finished it, or until the robot is stuck on the
     * way ({@link #robotStuck()}).
     *
     * <p>Ivy's own follow command waits for {@code follower.atParametricEnd()}, and that only
     * turns true one loop after the path has finished: Pedro finishes a path inside
     * {@code update()}, sends the drive motors zero power for that loop, and switches to
     * holding the end point on the next one. {@link #pathFinished()} is already true in the
     * loop the path finishes, so the next command starts one loop earlier, after every path of
     * this routine.
     */
    private Command followPath(Path path) {
        return Command.build()
                .setStart(() -> startPath(path))
                .setDone(() -> pathFinished() || robotStuck());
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
     * back before that (it pushes against a wall, a flower, a ball or another robot, or its
     * position is a little off) would otherwise follow that path for the rest of the
     * autonomous and never get to the commands after it.
     *
     * @return true when the robot has stayed within {@link #STUCK_MOVE_IN} and
     *         {@link #STUCK_TURN_DEG} of one pose for {@link ThreeTipHRConfig#PATH_STUCK_MS}
     *         since the path began or since it last moved
     */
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
     * Turns the turret off: its servos get zero power (DISABLED mode) until
     * {@link #turretOn()}, and shots no longer wait for it. A shot is then aimed by the
     * robot's heading and wherever the turret was left.
     */
    public Command turretOff() {
        return instant(() -> {
            if (turret != null) {
                turret.setMode(TurretSubsystem.TurretMode.DISABLED);
            }
        });
    }

    /** Turns the turret on again after {@link #turretOff()}: back to the next shot spot's angle. */
    public Command turretOn() {
        return instant(() -> {
            if (turret != null) {
                turret.setMode(TurretSubsystem.TurretMode.HOME);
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
     * Holds the turret still for a shot, but only if it has reached its angle. If it has not
     * (the wait for it ran out), it keeps turning there while the balls leave, which is
     * better than being held at the wrong angle.
     */
    private void freezeTurretOnAngle() {
        setTurretShotFreeze(turretOnAngle());
    }

    /**
     * @return true when a shot does not have to wait for the turret: it has reached the angle
     *         of the next shot spot, or there is no turret to wait for (not used in this
     *         auto, turned off with {@link #turretOff()}, or stopped by an encoder fault)
     */
    private boolean turretOnAngle() {
        if (turret == null || turret.hasEncoderFault()
                || turret.getMode() != TurretSubsystem.TurretMode.HOME) {
            return true;
        }
        return turret.isOnTarget();
    }

    /**
     * Waits until the turret has reached the angle of the next shot spot, at most
     * {@link ThreeTipHRConfig#SHOT_READY_TIMEOUT_MS}.
     */
    private Command waitForTurret() {
        final long[] startNanos = {0};
        return Command.build()
                .setStart(() -> startNanos[0] = System.nanoTime())
                .setDone(() -> turretOnAngle()
                        || (System.nanoTime() - startNanos[0]) / 1.0e6
                        >= ThreeTipHRConfig.SHOT_READY_TIMEOUT_MS);
    }

    /**
     * The first shot, from the start position (there is no path before it). The flywheels
     * start from a stop at Play and the turret starts straight ahead, so this waits until
     * both are there ({@link #waitUntilReadyToShoot}), then feeds the balls.
     */
    public Command shootAtStart() {
        return inOrder(
                waitUntilReadyToShoot(start, ThreeTipHRConfig.FIRST_SHOT_READY_TIMEOUT_MS),
                feedBalls()
        );
    }

    /**
     * The shot at a point the robot has just driven to with {@link #driveToShot}: waits until
     * the robot is ready ({@link #waitUntilReadyToShoot}), then feeds the balls.
     *
     * @param shotPose the shot point
     */
    private Command shootWhenReady(Pose shotPose) {
        return inOrder(
                waitUntilReadyToShoot(shotPose, ThreeTipHRConfig.SHOT_READY_TIMEOUT_MS),
                feedBalls()
        );
    }

    /**
     * Follows a path that ends at a shot point, then holds the shot pose.
     *
     * <p>Pedro calls a path finished once the robot is past 97.5 % of it. On the short paths
     * to points 8 and 10 that mark is about an inch from the end, and the robot creeps over
     * it with almost no power. So this also finishes as soon as the robot has all but stopped
     * within {@link ThreeTipHRConfig#SHOT_ARRIVE_DISTANCE_IN} of the shot point, and, like
     * every path, when the robot is stuck on the way ({@link #robotStuck()}).
     *
     * <p>Either way the follower is then told to hold the shot pose. That is what turns the
     * robot to the heading of the shot point: while a path is still being followed, the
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

    /** @return true when the robot has all but stopped close to a shot point */
    private boolean stoppedCloseTo(Pose shotPose) {
        Pose pose = follower.pose();
        double inchesAway = Math.hypot(shotPose.x() - pose.x(), shotPose.y() - pose.y());
        return inchesAway <= ThreeTipHRConfig.SHOT_ARRIVE_DISTANCE_IN
                && follower.velocity().linSpeed() <= ThreeTipHRConfig.SHOT_MAX_SPEED_IN_PER_S;
    }

    /**
     * Waits until a shot from {@code shotPose} can be fed. The gate stays closed meanwhile.
     * Ready is:
     * <ul>
     *   <li>the robot has stood still at the shot heading for
     *       {@link ThreeTipHRConfig#SHOT_SETTLE_MS} without a break ({@link #robotNotStill}),
     *       and</li>
     *   <li>right now the turret is on its angle and both flywheels are at speed. They are
     *       not asked to stay there for the settle time: both checks are steady by
     *       themselves, and a flywheel reading that flickers at the edge of its tolerance
     *       must not restart the wait.</li>
     * </ul>
     *
     * <p>It gives up after {@code timeoutMs}, so a flywheel or a turret that never gets there
     * cannot stop the auto: the balls are then fed anyway. Either way the result goes to
     * the telemetry ({@link #noteShot}).
     *
     * @param shotPose  the pose the robot shoots from
     * @param timeoutMs the longest this waits
     */
    private Command waitUntilReadyToShoot(Pose shotPose, double timeoutMs) {
        return Command.build()
                .setStart(() -> {
                    readyWaitStartNanos = System.nanoTime();
                    robotStill = false;
                })
                .setDone(() -> readyOrTimedOut(shotPose, timeoutMs));
    }

    /**
     * One check of {@link #waitUntilReadyToShoot}, run once per loop.
     *
     * @return true when the wait is over, because the robot is ready or the time is up
     */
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

    /**
     * @param shotPose the pose the robot shoots from
     * @return empty when the robot stands still at the heading of {@code shotPose} (see the
     *         SHOT_ values in {@link ThreeTipHRConfig}); otherwise what is not there yet, as
     *         text for the telemetry
     */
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

    /** @return the robot heading minus the heading of {@code shotPose}, degrees, -180 to 180 */
    private double headingOffDegrees(Pose shotPose) {
        return Math.toDegrees(
                Angle.normalizeSigned(follower.pose().heading() - shotPose.heading()));
    }

    /**
     * Records what the robot looked like when the balls of a shot started to leave, for the
     * "Shot" lines on the Driver Station and the robot log (tag 3TIP_HR). Use it to tune the
     * spot: the heading and the turret angle the balls left with, and the flywheel speeds.
     *
     * @param shotPose   the pose the robot shoots from
     * @param waitedMs   how long the shot waited to be ready
     * @param waitingFor what it was still waiting for when the wait ran out, empty if it
     *                   was ready
     */
    private void noteShot(Pose shotPose, double waitedMs, String waitingFor) {
        String turretText;
        if (turret == null) {
            turretText = "no turret";
        } else {
            turretText = String.format("turret %.1f (wanted %.1f)",
                    turret.getCurrentAngleDegrees(), nextShot.turretDeg());
            // A turret that is not being aimed is not waited for, so say so here: the shot
            // can be "ready" with the turret anywhere.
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

    /**
     * Feeds the balls at a shot point: holds the turret still, opens the gate and runs the
     * intake and transfer for {@link ThreeTipHRConfig#SHOOT_FEED_TIME_MS}, then stops them,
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
     * Makes the given shot spot the next one: from now on the flywheels run at its RPM and P
     * and the turret turns to its angle (see the loop in {@link #runOpMode()}).
     */
    private Command nextShotAt(ShotSpot spot) {
        return instant(() -> {
            nextShot = spot;
            // Tell the turret and the flywheels now, not on the next loop. Until they know,
            // both still report "on angle" and "at speed" for the spot before, and a command
            // that runs later in this same loop must not mistake that for being ready.
            setTurretTarget();
            setShooterTarget();
        });
    }

    /**
     * Sets the flywheels to the RPM and P of the next shot spot (see {@link ShotSpot}).
     * The values are read every loop, so a Panels edit takes effect right away.
     */
    private void setShooterTarget() {
        outtake.outtakeAt(nextShot.rpm(), nextShot.p());
    }

    /**
     * Tells the turret to hold the angle of the next shot spot. Read every loop like the RPM,
     * so a Panels edit takes effect right away.
     */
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
        // Builds the points from Panels and gives the follower the start pose (and records it
        // as the TeleOp hand-off pose in case auto is stopped before it ever moves).
        syncStartPose();

        // Turret: built AFTER the follower, because its encoder is read through a
        // drive motor port (Turret.ENCODER_PORT). From Play on it holds the angle of the next
        // shot spot (HOME mode is "hold a fixed angle on the robot"); it never tracks the hive.
        if (TURRET_ENABLED) {
            turret = new TurretSubsystem(hardwareMap);
            turret.setMode(TurretSubsystem.TurretMode.HOME);
            setTurretTarget();
        }

        // Encoder reads: with this, one answer from a hub serves every encoder count and motor
        // speed that is read from it in a loop (the turret angle and both flywheel speeds),
        // instead of one question to the hub for each. A question takes a few milliseconds,
        // so every loop gets shorter. AUTO asks the hub again as soon as a value is read a
        // second time, so every loop still works with values read in that loop. The SDK turns
        // this off again by itself when the OpMode ends: TeleOp is not changed.
        if (ThreeTipHRConfig.BULK_READS) {
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            }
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
            } else {
                telemetry.addData("Turret", "a fixed angle per shot spot, no hive tracking."
                        + " First shot: %.1f deg on the robot", ShotSpot.START.turretDeg());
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
                // The turret holds the next shot spot's angle and the flywheels run at its
                // RPM throughout the auto, so both are there when the robot arrives.
                if (turret != null) {
                    setTurretTarget();
                    turret.update(follower.pose());
                }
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
            telemetry.addData("Next shot", "%s: %.0f RPM, P %.4f, turret %.1f deg",
                    nextShot, nextShot.rpm(), nextShot.p(), nextShot.turretDeg());
            // One line per shot taken so far. They stay on the screen after the auto ends.
            for (ShotSpot spot : SHOT_SPOTS) {
                if (shotNotes[spot.ordinal()] != null) {
                    telemetry.addData("Shot " + spot, shotNotes[spot.ordinal()]);
                }
            }
            telemetry.addData("Outtake RPM (L/R)", "%.0f / %.0f (atSpeed=%b)",
                    outtake.getLeftRpm(), outtake.getRightRpm(), outtake.atSpeed());
            telemetry.addData("Outtake Gate", outtake.isGateOpen() ? "OPEN" : "CLOSED");
            telemetry.addData("Flower servo command", "%.2f", flowerServo.getPosition());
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
        if (turret != null) {
            turret.stop();
        }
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
        Curve curve = path.curve;
        double turnIn = Range.clip(ThreeTipHRConfig.FAST_TURN_IN_FRACTION, 0.02, 0.45);
        double turnOut = Range.clip(ThreeTipHRConfig.FAST_TURN_OUT_FRACTION, 0.02, 0.45);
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
     * makes it turn the other way.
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

    public Path path1() {
        // Half a turn (heading 90 to 270) on the way to point 1: see POINT1_TURN_CLOCKWISE.
        return evenTurn(Paths.curve(start, point1Control1, point1), start, point1,
                ThreeTipHRConfig.POINT1_TURN_CLOCKWISE);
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
        // Tail first: the robot backs away from the left flower and keeps its back leading.
        return fastLeg(Paths.curve(point7, point8Control1, point8), point7, point8, true);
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
