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
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "2_Tip_Auto", group = "Autonomous",
        preselectTeleOp = RobotConstants.OpModeNames.TELEOP_AFTER_AUTO)
public class TestAuto extends LinearOpMode {

    private Follower follower;
    private IntakeSubsystem intake;
    private Servo flowerServo;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // The path points. They come from RobotConstants.TestAutoPoints (editable in Panels) and
    // are rebuilt by refreshPoints() while waiting for Play and when Play is pressed, so they
    // are not final. Control points only use X and Y (a Bezier control point has no heading).
    private Pose start;
    private final Pose firstStop = poseFactory.of(59, 14, 90);
    private final Pose somth = poseFactory.of(23.5, 57, 180);
    private final Pose somth1 = poseFactory.of(55,96, 0);
    private final Pose somth2 = poseFactory.of(47.5,124.89, 90);
    public static final Pose TOP_ANGLE_SHOOT = new Pose(29.5, 144.1, Math.toRadians(285));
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

    // The start pose last given to the follower, so an edit of it can be detected.
    private boolean startApplied = false;
    private double appliedStartX;
    private double appliedStartY;
    private double appliedStartHeadingDeg;

    /** Rebuilds every point from the live values in {@link RobotConstants.TestAutoPoints}. */
    private void refreshPoints() {
        start = poseFactory.of(
                RobotConstants.TestAutoPoints.START_X,
                RobotConstants.TestAutoPoints.START_Y,
                RobotConstants.TestAutoPoints.START_HEADING_DEG);
        point1 = poseFactory.of(
                RobotConstants.TestAutoPoints.POINT1_X,
                RobotConstants.TestAutoPoints.POINT1_Y,
                RobotConstants.TestAutoPoints.POINT1_HEADING_DEG);
        point2 = poseFactory.of(
                RobotConstants.TestAutoPoints.POINT2_X,
                RobotConstants.TestAutoPoints.POINT2_Y,
                RobotConstants.TestAutoPoints.POINT2_HEADING_DEG);
        point2Control1 = poseFactory.of(
                RobotConstants.TestAutoPoints.POINT2_CONTROL1_X,
                RobotConstants.TestAutoPoints.POINT2_CONTROL1_Y, 0);
        point3 = poseFactory.of(
                RobotConstants.TestAutoPoints.POINT3_X,
                RobotConstants.TestAutoPoints.POINT3_Y,
                RobotConstants.TestAutoPoints.POINT3_HEADING_DEG);
        point3Control1 = poseFactory.of(
                RobotConstants.TestAutoPoints.POINT3_CONTROL1_X,
                RobotConstants.TestAutoPoints.POINT3_CONTROL1_Y, 0);
        point3Control2 = poseFactory.of(
                RobotConstants.TestAutoPoints.POINT3_CONTROL2_X,
                RobotConstants.TestAutoPoints.POINT3_CONTROL2_Y, 0);
        point4 = poseFactory.of(
                RobotConstants.TestAutoPoints.POINT4_X,
                RobotConstants.TestAutoPoints.POINT4_Y,
                RobotConstants.TestAutoPoints.POINT4_HEADING_DEG);
        point4Control1 = poseFactory.of(
                RobotConstants.TestAutoPoints.POINT4_CONTROL1_X,
                RobotConstants.TestAutoPoints.POINT4_CONTROL1_Y, 0);
        point4Control2 = poseFactory.of(
                RobotConstants.TestAutoPoints.POINT4_CONTROL2_X,
                RobotConstants.TestAutoPoints.POINT4_CONTROL2_Y, 0);
        point5 = poseFactory.of(
                RobotConstants.TestAutoPoints.POINT5_X,
                RobotConstants.TestAutoPoints.POINT5_Y,
                RobotConstants.TestAutoPoints.POINT5_HEADING_DEG);
        point6 = poseFactory.of(
                RobotConstants.TestAutoPoints.POINT6_X,
                RobotConstants.TestAutoPoints.POINT6_Y,
                RobotConstants.TestAutoPoints.POINT6_HEADING_DEG);
        park = poseFactory.of(
                RobotConstants.TestAutoPoints.PARK_X,
                RobotConstants.TestAutoPoints.PARK_Y,
                RobotConstants.TestAutoPoints.PARK_HEADING_DEG);
    }

    /**
     * Re-reads the points from Panels and, the first time and whenever the START values
     * were edited, gives the follower (and the TeleOp hand-off) the new start pose. The
     * follower is only touched when the start changed, not on every loop.
     */
    private void syncStartPose() {
        refreshPoints();
        if (!startApplied
                || RobotConstants.TestAutoPoints.START_X != appliedStartX
                || RobotConstants.TestAutoPoints.START_Y != appliedStartY
                || RobotConstants.TestAutoPoints.START_HEADING_DEG != appliedStartHeadingDeg) {
            follower.setPose(start);
            follower.update();
            // Hand-off to TeleOp starts at the auto start pose, in case auto is
            // stopped before it ever moves.
            blackboard.put(RobotBlackboard.LAST_AUTO_POSE, start);
            appliedStartX = RobotConstants.TestAutoPoints.START_X;
            appliedStartY = RobotConstants.TestAutoPoints.START_Y;
            appliedStartHeadingDeg = RobotConstants.TestAutoPoints.START_HEADING_DEG;
            startApplied = true;
        }
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, Paths.line(start, firstStop).linear(start, firstStop)),
                runIntakeAndTransfer(),
                // Starts from the first stop, where the robot is now.
                // Slowed. Pedro applies the limit only while it follows this one path.
                follow(follower, Paths.line(firstStop, point1).linear(firstStop, point1)),
                // Slowed. Pedro applies the limit only while it follows this one path.
                follow(follower, Paths.curve(point1, point2Control1, point2).constant(point2)
                        .with(Constants.foresightConfig.maxPathSpeed.at(Range.clip(
                                RobotConstants.TestAutoPoints.POINT2_SPEED, 0.1, 1.0)))),
                waitMs(750),
                stopIntakeAndTransfer(),
                follow(follower, Paths.curve(point2, point3Control1, point3Control2, point3).linear(point2, point3)),
                follow(follower, Paths.curve(point3, point4Control1, point4Control2, point4).linear(point3, point4)),
                flowerPositionC(),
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
                follow(follower, Paths.line(point3, park).linear(point3, park))
        );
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

    /**
     * Twitches the flower servo between position B and the twitch position for
     * {@code durationMs}, starting with a move to the twitch position, and leaves it at B.
     */
    public Command twitchFlower(double durationMs) {
        ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(timer::reset)
                .setExecute(() -> {
                    long step = (long) (timer.milliseconds()
                            / RobotConstants.FlowerRamp.TWITCH_INTERVAL_MS);
                    flowerServo.setPosition(step % 2 == 0
                            ? RobotConstants.FlowerRamp.TWITCH_POSITION
                            : RobotConstants.FlowerRamp.POSITION_B);
                })
                .setDone(() -> timer.milliseconds() >= durationMs)
                .setEnd(endCondition ->
                        flowerServo.setPosition(RobotConstants.FlowerRamp.POSITION_B));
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

    @Override
    public void runOpMode() {
        Scheduler.reset();
        intake = new IntakeSubsystem(hardwareMap);
        flowerServo = hardwareMap.get(Servo.class, RobotConstants.FlowerRamp.NAME);
        flowerServo.setPosition(RobotConstants.FlowerRamp.POSITION_A);
        follower = Constants.create(hardwareMap);
        // Builds the points from Panels and gives the follower the start pose (and records
        // it as the TeleOp hand-off pose in case auto is stopped before it ever moves).
        syncStartPose();

        while (opModeInInit()) {
            // Pick up path points edited in Panels (a changed start pose moves the follower).
            syncStartPose();
            // Same for the flower ramp's starting position.
            flowerServo.setPosition(RobotConstants.FlowerRamp.POSITION_A);

            telemetry.addLine("2_Tip_Auto ready");
            telemetry.addLine("Path points: edit them in Panels (RobotConstants > TestAutoPoints)"
                    + " before Play.");
            telemetry.addData("Start X / Y / Heading", "%.1f in / %.1f in / %.1f deg",
                    RobotConstants.TestAutoPoints.START_X,
                    RobotConstants.TestAutoPoints.START_Y,
                    RobotConstants.TestAutoPoints.START_HEADING_DEG);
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
            follower.update();
            // Save the latest pose every loop so TeleOp starts from wherever
            // autonomous ended, even if it is stopped early or times out.
            // A Stop can interrupt the Pinpoint read and return invalid values,
            // so do not overwrite the last good pose.
            if (!isStopRequested()) {
                blackboard.put(RobotBlackboard.LAST_AUTO_POSE, follower.pose());
            }
            Scheduler.execute();
            // Apply whatever the commands requested this loop to the hardware.
            intake.update();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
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
        flowerServo.setPosition(RobotConstants.FlowerRamp.POSITION_A);
    }
}
