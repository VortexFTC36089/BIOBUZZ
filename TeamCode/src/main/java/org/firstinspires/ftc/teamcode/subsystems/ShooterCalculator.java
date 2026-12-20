package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Projectile physics for the shooter: how fast the flywheel must spin to put a ball into
 * the Red HIVE CELL from where the robot is standing. No hardware, no state.
 *
 * <p>Field: 144 in x 144 in, origin {@code (0, 0)} at the bottom-left corner, all lengths
 * in inches. The robot on the lower half of the field ({@code Y < 72}) shoots at the
 * Audience CELL, on the upper half at the Scoring CELL.
 *
 * <h3>Equations</h3>
 * <ol>
 *   <li>Horizontal distance: {@code d = hypot(targetX - robotX, targetY - robotY)}</li>
 *   <li>Exit speed at release, for a fixed launch angle {@code theta} and height
 *       difference {@code deltaZ} between release and target:
 *       {@code v0 = sqrt(g d^2 / (2 cos^2(theta) (d tan(theta) - deltaZ)))}</li>
 *   <li>Flywheel surface speed, adding the energy lost climbing the deflector gap and
 *       dividing by the efficiency: {@code vFlywheel = sqrt(v0^2 + 2 g hGap) / efficiency}</li>
 *   <li>RPM: {@code rpm = vFlywheel * 60 / (pi * wheelDiameter)}</li>
 * </ol>
 *
 * <p>No air drag, spin or robot motion is modelled. {@link #EFFICIENCY_FACTOR} is where
 * the real robot's differences are tuned out.
 *
 * <p>Every non-final field is live-tunable from Panels.
 */
@Configurable
public final class ShooterCalculator {

    private ShooterCalculator() {
    }

    // ---- Field targets ----
    public static double TARGET_X_INCHES = 59.25;
    public static double AUDIENCE_CELL_Y_INCHES = 62.58;
    public static double SCORING_CELL_Y_INCHES = 81.42;
    /** Robot Y below this aims at the Audience CELL, otherwise the Scoring CELL. */
    public static double FIELD_CENTER_Y_INCHES = 72.0;
    /** Height of the CELL opening, inches. */
    public static double TARGET_HEIGHT_INCHES = 59.55;

    // ---- Launcher ----
    /** Height the ball leaves the flywheel, inches. */
    public static double EXIT_HEIGHT_INCHES = 10.9449;
    /** Deflector gap the ball rises through after the flywheel, inches. */
    public static double DEFLECTOR_GAP_INCHES = 4.5;
    /** Launch angle above horizontal, degrees. */
    public static double LAUNCH_ANGLE_DEGREES = 46.0;
    /** Gravity, inches per second squared. */
    public static final double GRAVITY_IN_PER_SEC2 = 386.09;

    // ---- Flywheel ----
    /** Flywheel diameter, inches. Change to 2.834645669 for the smaller wheel. */
    public static double WHEEL_DIAMETER_INCHES = 4.0;
    /** Fraction of the flywheel surface speed the ball actually gets, in (0, 1]. */
    public static double EFFICIENCY_FACTOR = 0.85;

    /**
     * @param robotY inches from the bottom field wall
     * @return Y of the CELL on the robot's half of the field, inches
     */
    public static double getTargetY(double robotY) {
        return robotY < FIELD_CENTER_Y_INCHES ? AUDIENCE_CELL_Y_INCHES : SCORING_CELL_Y_INCHES;
    }

    /**
     * @param robotX inches from the left field wall
     * @param robotY inches from the bottom field wall
     * @return horizontal distance from the robot to the active CELL, inches
     */
    public static double getDistance(double robotX, double robotY) {
        return Math.hypot(TARGET_X_INCHES - robotX, getTargetY(robotY) - robotY);
    }

    /**
     * Flywheel speed needed to score from this spot.
     *
     * @param robotX inches from the left field wall
     * @param robotY inches from the bottom field wall
     * @return target RPM, or {@code 0.0} when there is no valid shot (on top of the CELL,
     *         too close for this launch angle to reach it, or bad constants)
     */
    public static double calculateRPM(double robotX, double robotY) {
        double d = getDistance(robotX, robotY);
        if (!(d > 0.0)) {
            return 0.0;
        }

        double theta = Math.toRadians(LAUNCH_ANGLE_DEGREES);
        double cos = Math.cos(theta);
        double releaseHeight = EXIT_HEIGHT_INCHES + DEFLECTOR_GAP_INCHES;
        double deltaZ = TARGET_HEIGHT_INCHES - releaseHeight;

        // The ball can only reach the target if the launch line is above it at distance d.
        double denominator = 2.0 * cos * cos * (d * Math.tan(theta) - deltaZ);
        if (!(denominator > 0.0)) {
            return 0.0;
        }

        double v0 = Math.sqrt((GRAVITY_IN_PER_SEC2 * d * d) / denominator);
        if (!(EFFICIENCY_FACTOR > 0.0) || !(WHEEL_DIAMETER_INCHES > 0.0)) {
            return 0.0;
        }
        double vFlywheel = Math.sqrt(v0 * v0 + 2.0 * GRAVITY_IN_PER_SEC2 * DEFLECTOR_GAP_INCHES)
                / EFFICIENCY_FACTOR;
        double rpm = (vFlywheel * 60.0) / (Math.PI * WHEEL_DIAMETER_INCHES);

        return Double.isFinite(rpm) && rpm > 0.0 ? rpm : 0.0;
    }
}
