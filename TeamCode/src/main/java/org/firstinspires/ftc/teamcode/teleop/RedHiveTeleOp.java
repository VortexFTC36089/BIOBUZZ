package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RobotBlackboard;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.ToggleButton;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

/**
 * TeleOp that drives the chassis and keeps the turret aimed at the Red HIVE.
 *
 * <p>Gamepad 1: left stick drives, right stick turns (robot-centric).
 * Gamepad 2: Dpad Up makes the turret's current position its zero (straight ahead).
 *
 * <p>The turret is zeroed at Init, so it must point straight ahead then. It starts
 * moving by itself on Play.
 *
 * <p>The robot starts from the pose the last autonomous ended at, or from
 * {@link RobotConstants.Field#START_POSE} if none ran. The turret aims from that pose,
 * so a wrong start pose gives a wrong aim.
 */
@TeleOp(name = "Red Hive TeleOp", group = RobotConstants.OpModeGroups.TELEOP)
public class RedHiveTeleOp extends OpMode {

    private Follower follower;
    private TurretSubsystem turretSubsystem;
    private final ToggleButton zeroButton = new ToggleButton();
    private String startPoseSource = "";

    @Override
    public void init() {
        // This project uses Pedro Pathing 3: the follower is built from Constants.
        follower = Constants.create(hardwareMap);

        Pose autoPose = RobotBlackboard.getPose(blackboard, RobotBlackboard.LAST_AUTO_POSE);
        if (autoPose != null) {
            follower.setPose(autoPose);
            startPoseSource = "FROM AUTO";
        } else {
            follower.setPose(RobotConstants.Field.START_POSE);
            startPoseSource = "DEFAULT START (no saved auto pose)";
        }

        // Built after the follower: the turret encoder is read through a drive motor port.
        turretSubsystem = new TurretSubsystem(hardwareMap);
    }

    /** Nothing moves here: the servos are unpowered, so the turret can be turned by hand. */
    @Override
    public void init_loop() {
        if (zeroButton.update(gamepad2.dpad_up)) {
            turretSubsystem.resetEncoderZero();
        }
        turretSubsystem.refresh();

        telemetry.addLine("Red Hive TeleOp ready");
        telemetry.addData("Start pose", startPoseSource);
        telemetry.addData("currentTicks (live)", turretSubsystem.getCurrentTicks());
        telemetry.addData("Turret angle (deg, live)", "%.1f", turretSubsystem.getCurrentAngleDeg());
        telemetry.addLine("Turret must point STRAIGHT AHEAD. G2 Dpad Up = zero it here.");
        telemetry.addLine("Check: turn the turret LEFT by hand, currentTicks must go UP."
                + " If it goes DOWN, flip ENCODER_REVERSED.");
        telemetry.addLine("The turret starts moving by itself when you press Play. Hands clear.");
        telemetry.update();
    }

    @Override
    public void start() {
        // The autonomous pose has now been used; do not reuse it in a later TeleOp.
        blackboard.remove(RobotBlackboard.LAST_AUTO_POSE);
    }

    @Override
    public void loop() {
        // FTC sticks: up and left are negative. Pedro: +X forward, +Y left, CCW positive.
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;
        follower.manual(forward, strafe, turn);

        if (zeroButton.update(gamepad2.dpad_up)) {
            turretSubsystem.resetEncoderZero();
        }

        follower.update();
        Pose pose = follower.pose();
        turretSubsystem.update(pose);

        telemetry.addData("robotX (in)", "%.2f", pose.x());
        telemetry.addData("robotY (in)", "%.2f", pose.y());
        telemetry.addData("robotHeadingDeg", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("Target CELL", "%s (%.2f, %.2f)", turretSubsystem.getTargetCell(),
                turretSubsystem.getTargetX(), turretSubsystem.getTargetY());
        telemetry.addData("currentTicks", turretSubsystem.getCurrentTicks());
        telemetry.addData("targetTicks", "%.0f", turretSubsystem.getTargetTicks());
        telemetry.addData("tickError", "%.0f", turretSubsystem.getTickError());
        telemetry.addData("Turret angle (deg)", "%.1f now / %.1f target",
                turretSubsystem.getCurrentAngleDeg(), turretSubsystem.getRelativeAngleDeg());
        telemetry.addData("Turret power", "%.2f", turretSubsystem.getPower());
        telemetry.addData("Start pose was", startPoseSource);
        telemetry.addLine("G2 Dpad Up = zero the turret (must point straight ahead)");
        telemetry.update();
    }

    /** Safe if init() failed partway. */
    @Override
    public void stop() {
        if (turretSubsystem != null) {
            turretSubsystem.stop();
        }
        if (follower != null) {
            follower.manual(0.0, 0.0, 0.0);
            follower.update();
        }
    }
}
