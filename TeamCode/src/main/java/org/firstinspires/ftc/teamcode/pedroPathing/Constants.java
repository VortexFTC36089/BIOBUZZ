package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * Pedro Pathing 3 robot configuration.
 *
 * <p>This is the only file the follower reads for drivetrain names, Pinpoint
 * offsets, and Foresight (path-following) gains. OpModes should call
 * {@link #create(HardwareMap)} and not construct a {@link Follower} themselves.
 *
 * <p>Hardware this file assumes:
 * <ul>
 *   <li>Four mecanum motors named in {@link RobotConstants.Drive}</li>
 *   <li>A goBILDA Pinpoint named in {@link RobotConstants.Localizer}</li>
 * </ul>
 *
 * <p>Pedro 3 no longer uses {@code FollowerBuilder} / {@code FollowerConstants}
 * from 2.x. The current constructor is
 * {@code new Follower(localizer, drivetrain, foresight)}.
 *
 * <p>Coordinate system (from official Pedro docs):
 * <ul>
 *   <li>+X is forward, +Y is left, heading is radians, counterclockwise positive</li>
 *   <li>{@code follower.pose()} x/y are inches</li>
 * </ul>
 */
public final class Constants {


    /**
     * Mecanum motor names and directions.
     *
     * <p>Left-side REVERSE / right-side FORWARD is the usual mecanum starting
     * point so "forward power" actually drives toward the intake/front.
     * Confirm with the Mecanum AutoTuner before trusting it.
     */
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(RobotConstants.Drive.FRONT_LEFT);
        c.frontRightName.set(RobotConstants.Drive.FRONT_RIGHT);
        c.backLeftName.set(RobotConstants.Drive.BACK_LEFT);
        c.backRightName.set(RobotConstants.Drive.BACK_RIGHT);
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    /**
     * goBILDA Pinpoint localizer.
     *
     * <p>Offsets are inches from the robot center of rotation. Zeros compile
     * but will report the wrong pose until AutoTune (or a tape measure)
     * fills them in. Do not copy another team's offsets.
     */
//    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
//        c.name.set(RobotConstants.Localizer.PINPOINT);
//        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
//        c.xPodOffset.set(-3.99);// ~~101.357mm got these results using the CAD and The Diagram provided by Pedro Pathing.
//        c.yPodOffset.set(-3.76); // ~~95.735mm got these results using the CAD and The Diagram provided by Pedro Pathing.
////        c.xPodOffset.set(-6.6);
////        c.yPodOffset.set(-6.6);
//        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
//        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
//        c.globalDistanceUnit.set(DistanceUnit.INCH);
//        c.offsetUnits.set(DistanceUnit.INCH);
//    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(2.7130772748331387);
        // Was 4.317647378275714: the sideways pod reading had the wrong sign (Y shifted about 16 in
        // after a 180 degree turn). Verify with a turn in place; see CHANGES_Murali_Ravi.md.
        c.yPodOffset.set(-3.8);
//        c.xPodOffset.set(-3.86);
//        c.yPodOffset.set(3.76);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
// Latest values but dont know if its right
//    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
//        c.name.set("pinpoint");
//        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
//        c.xPodOffset.set(-1.310609832523376);
//        c.yPodOffset.set(1.811741506020854);
//        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
//        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
//        c.globalDistanceUnit.set(DistanceUnit.INCH);
//        c.offsetUnits.set(DistanceUnit.INCH);
//    });


    /**
     * Foresight path-following algorithm.
     *
     * <p>Only the official starting proportional gains are set here. Brake
     * coefficients and max velocities are robot-specific; inventing them
     * makes autonomous worse, not better. Run Foresight AutoTune and paste
     * the generated block over this config.
     **/
//    public static ForesightConfig foresightConfig = new ForesightConfig(
//            c -> {
//                Controller primaryTranslationalForward = Controller.proportional(0.31947847279123487);
//                Controller secondaryTranslationalForward = Controller.proportional(0.11803875907434708);
//                Controller primaryTranslationalLateral = Controller.proportional(0.3847987901170078);
//                Controller secondaryTranslationalLateral = Controller.proportional(0.14217287093519593);
//
//                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
//                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));
//
//                c.coast.set(Controller.proportionalFeedforward(0.013639059646833965));
//                c.brake.set(Controller.proportionalFeedforward(0.01159320069980887));
//
//                c.headingFeedback.set(Controller.proportional(3.730101582067613));
//                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04894892489595109, 0.0027870785862719066));
//
//                c.linearBrakeCoefficients.set(Matrix.diag(0.06519159470768404, 0.07263570836396714));
//                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0019698379151782863, 0.0012798257883759566));
//
//                c.maxAchievableForwardVelocity.set(76.32474899487377);
//                c.maxAchievableStrafeVelocity.set(60.411890873151094);
//                c.naturalForwardDeceleration.set(36.51264404148637);
//                c.naturalStrafeDeceleration.set(64.61405850864067);
//
//    );

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.30516435405842945);
                Controller secondaryTranslationalForward = Controller.proportional(0.11275007468287228);
                Controller primaryTranslationalLateral = Controller.proportional(0.3769307456779136);
                Controller secondaryTranslationalLateral = Controller.proportional(0.13926583875297005);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013889639856973534));
                c.brake.set(Controller.proportionalFeedforward(0.011806193878427504));

                c.headingFeedback.set(Controller.proportional(3.2954355104789057));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04739933233143275, 0.0033046021528174096));

                c.linearBrakeCoefficients.set(Matrix.diag(0.1013611130332709, 0.07691678687541725));
                c.quadraticBrakeCoefficients.set(Matrix.diag(9.96025654143698E-4, 0.0012480820241741496));

                c.maxAchievableForwardVelocity.set(65.82046444019753);
                c.maxAchievableStrafeVelocity.set(55.001635586836095);
                c.naturalForwardDeceleration.set(34.70858901491272);
                c.naturalStrafeDeceleration.set(66.09352867842668);
            }
    );

    /**
     * Builds a follower for this robot using the configs above.
     *
     * @param h FTC hardware map from the running OpMode
     * @return a follower that owns drive motors, Pinpoint, and Foresight
     */
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
