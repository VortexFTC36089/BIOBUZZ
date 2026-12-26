package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Corrects the chassis align heading with headings tuned on the field: 3 spots in the
 * bottom half and 3 spots in the top half. It works like {@link TurretAngleTable}, but for
 * the heading the whole robot turns to (Gamepad 1 Triangle, see {@link ChassisAligner}).
 *
 * <p>The aligner already works out the heading to the hive from the robot's position. At a
 * tuned spot you tell it the robot heading that really scores. The difference between the
 * two is the correction (the error) for that spot:
 *
 * <pre>
 * correction = tuned heading - calculated heading (at that spot's X and Y)
 * align heading = calculated heading (where the robot is now) + correction
 * </pre>
 *
 * <ul>
 *    <li>Only the spots on the aimed side of the field are used: the 3 points below plus the
 *        measured spots of {@link ShooterSettings} that have a CHASSIS heading (edit them in
 *        {@code ShooterSettings.java}; "Test: Shooter Point Tuner" measures them).</li>
 *    <li>On a tuned spot, the robot turns to exactly the heading tuned there.</li>
 *    <li>Between spots the corrections are blended, nearer spots counting more. The blend
 *        never goes beyond the smallest or largest tuned correction.</li>
 *    <li>1 tuned spot on a side: that correction everywhere on the side.</li>
 *    <li>No tuned spot on a side: the calculated heading, unchanged.</li>
 * </ul>
 *
 * <p>The calculated heading includes {@link RobotConstants.ChassisAlign#TRIM_DEGREES}, and
 * so does every correction, so the trim cancels out on a side that has a tuned spot. It
 * only matters on a side with no tuned spot.
 *
 * <p>Headings are field headings in degrees, as shown on the Driver Station.
 *
 * <p>Tuning (Panels, {@code ChassisAlignTable}), in Main TeleOp:
 * <ol>
 *    <li>Drive to a spot and press Gamepad 1 Triangle to align.</li>
 *    <li>Set {@link #TUNING_HEADING_DEG} to the "calculated" heading on the Driver Station,
 *        then set {@link #TUNING_MODE} to true. The robot now turns to that heading.</li>
 *    <li>Change {@code TUNING_HEADING_DEG} until the balls go in.</li>
 *    <li>Put the X, Y and Heading (deg) shown on the Driver Station (the heading the robot
 *        really reached) into a point of that half of the field, and set the point's
 *        {@code TUNED} to true.</li>
 *    <li>Set {@code TUNING_MODE} back to false.</li>
 * </ol>
 *
 * <p>Panels edits are NOT saved to this file and are lost when the Robot Controller app
 * restarts: when the points are right, copy them here.
 */
@Configurable
public final class ChassisAlignTable {

    /** False ignores this table: the aligner uses only the calculated heading. */
    @Sorter(sort = 0) public static boolean ENABLED = true;

    /** True makes the aligner turn to {@link #TUNING_HEADING_DEG} everywhere. */
    @Sorter(sort = 1) public static boolean TUNING_MODE = false;
    @Sorter(sort = 2) public static double TUNING_HEADING_DEG = 0;

    // ---- Tuned spots. X and Y are Pedro field inches, headings are field degrees. ----
    // A point is ignored until its TUNED is true (0 degrees is a real heading).
    // TODO(team): tune all six on the robot (change X / Y to wherever you tune)

    // Bottom point 1: start position, back against the wall.
    @Sorter(sort = 10) public static boolean BOTTOM1_TUNED = false;
    @Sorter(sort = 11) public static double BOTTOM1_X = 56;
    @Sorter(sort = 12) public static double BOTTOM1_Y = 8;
    @Sorter(sort = 13) public static double BOTTOM1_HEADING_DEG = 0;

    // Bottom point 2: corner.
    @Sorter(sort = 20) public static boolean BOTTOM2_TUNED = false;
    @Sorter(sort = 21) public static double BOTTOM2_X = 25.4;
    @Sorter(sort = 22) public static double BOTTOM2_Y = 17.3;
    @Sorter(sort = 23) public static double BOTTOM2_HEADING_DEG = 0;

    // Bottom point 3: close to the hive.
    @Sorter(sort = 30) public static boolean BOTTOM3_TUNED = false;
    @Sorter(sort = 31) public static double BOTTOM3_X = 57;
    @Sorter(sort = 32) public static double BOTTOM3_Y = 35;
    @Sorter(sort = 33) public static double BOTTOM3_HEADING_DEG = 0;

    // Top point 1: against the top wall.
    @Sorter(sort = 40) public static boolean TOP1_TUNED = false;
    @Sorter(sort = 41) public static double TOP1_X = 60;
    @Sorter(sort = 42) public static double TOP1_Y = 136;
    @Sorter(sort = 43) public static double TOP1_HEADING_DEG = 0;

    // Top point 2: corner.
    @Sorter(sort = 50) public static boolean TOP2_TUNED = false;
    @Sorter(sort = 51) public static double TOP2_X = 29.5;
    @Sorter(sort = 52) public static double TOP2_Y = 134;
    @Sorter(sort = 53) public static double TOP2_HEADING_DEG = 0;

    // Top point 3: close to the hive.
    @Sorter(sort = 60) public static boolean TOP3_TUNED = false;
    @Sorter(sort = 61) public static double TOP3_X = 57;
    @Sorter(sort = 62) public static double TOP3_Y = 109;
    @Sorter(sort = 63) public static double TOP3_HEADING_DEG = 0;

    /** Closer to a tuned spot than this counts as being on it. */
    private static final double ON_SPOT_INCHES = 0.01;

    private ChassisAlignTable() {
        // Utility class.
    }

    /** @return true while the aligner should turn to {@link #TUNING_HEADING_DEG} */
    public static boolean isTuning() {
        return ENABLED && TUNING_MODE;
    }

    /**
     * @param pose where the robot is now
     * @param top  true when aiming at the top hive side
     * @return the field heading the robot should turn to, in radians within [-PI, PI]
     */
    public static double aimHeading(Pose pose, boolean top) {
        if (isTuning()) {
            return AngleUnit.normalizeRadians(Math.toRadians(TUNING_HEADING_DEG));
        }
        double calculated = ChassisAligner.headingToHive(pose.x(), pose.y(), top);
        if (!ENABLED) {
            return calculated;
        }
        double correction = Math.toRadians(correctionDegrees(pose, top));
        return AngleUnit.normalizeRadians(calculated + correction);
    }

    /** @return the blended correction (degrees) at a pose, 0 if that side has no tuned spot */
    public static double correctionDegrees(Pose pose, boolean top) {
        double weightedSum = 0.0;
        double totalWeight = 0.0;
        for (double[] point : points(top)) {
            if (point == null) {
                continue;
            }
            double pointX = point[0];
            double pointY = point[1];
            double correction = AngleUnit.normalizeDegrees(point[2]
                    - Math.toDegrees(ChassisAligner.headingToHive(pointX, pointY, top)));

            double distance = Math.hypot(pose.x() - pointX, pose.y() - pointY);
            if (distance < ON_SPOT_INCHES) {
                return correction;
            }
            // Inverse square distance: a spot half as far away counts four times as much.
            double weight = 1.0 / (distance * distance);
            weightedSum += weight * correction;
            totalWeight += weight;
        }
        double result = totalWeight > 0.0 ? weightedSum / totalWeight : 0.0;
        // A bad pose must not reach the drivetrain.
        return Double.isNaN(result) || Double.isInfinite(result) ? 0.0 : result;
    }

    /**
     * The tuned spots of one half as {x, y, heading}; null where not tuned. These are the 3
     * points of this file plus the measured spots of {@link ShooterSettings} that have a
     * CHASSIS heading and lie on this half.
     */
    private static double[][] points(boolean top) {
        return new double[][] {
                top ? point(TOP1_TUNED, TOP1_X, TOP1_Y, TOP1_HEADING_DEG)
                        : point(BOTTOM1_TUNED, BOTTOM1_X, BOTTOM1_Y, BOTTOM1_HEADING_DEG),
                top ? point(TOP2_TUNED, TOP2_X, TOP2_Y, TOP2_HEADING_DEG)
                        : point(BOTTOM2_TUNED, BOTTOM2_X, BOTTOM2_Y, BOTTOM2_HEADING_DEG),
                top ? point(TOP3_TUNED, TOP3_X, TOP3_Y, TOP3_HEADING_DEG)
                        : point(BOTTOM3_TUNED, BOTTOM3_X, BOTTOM3_Y, BOTTOM3_HEADING_DEG),
                spot(top, ShooterSettings.A_X, ShooterSettings.A_Y, ShooterSettings.A_CHASSIS),
                spot(top, ShooterSettings.B_X, ShooterSettings.B_Y, ShooterSettings.B_CHASSIS),
                spot(top, ShooterSettings.C_X, ShooterSettings.C_Y, ShooterSettings.C_CHASSIS),
                spot(top, ShooterSettings.D_X, ShooterSettings.D_Y, ShooterSettings.D_CHASSIS),
                spot(top, ShooterSettings.E_X, ShooterSettings.E_Y, ShooterSettings.E_CHASSIS),
                spot(top, ShooterSettings.F_X, ShooterSettings.F_Y, ShooterSettings.F_CHASSIS),
                spot(top, ShooterSettings.G_X, ShooterSettings.G_Y, ShooterSettings.G_CHASSIS),
                spot(top, ShooterSettings.H_X, ShooterSettings.H_Y, ShooterSettings.H_CHASSIS),
                spot(top, ShooterSettings.TOP_A_X, ShooterSettings.TOP_A_Y, ShooterSettings.TOP_A_CHASSIS),
                spot(top, ShooterSettings.TOP_B_X, ShooterSettings.TOP_B_Y, ShooterSettings.TOP_B_CHASSIS),
                spot(top, ShooterSettings.TOP_C_X, ShooterSettings.TOP_C_Y, ShooterSettings.TOP_C_CHASSIS),
                spot(top, ShooterSettings.TOP_D_X, ShooterSettings.TOP_D_Y, ShooterSettings.TOP_D_CHASSIS),
                spot(top, ShooterSettings.TOP_E_X, ShooterSettings.TOP_E_Y, ShooterSettings.TOP_E_CHASSIS),
                spot(top, ShooterSettings.TOP_F_X, ShooterSettings.TOP_F_Y, ShooterSettings.TOP_F_CHASSIS),
                spot(top, ShooterSettings.TOP_G_X, ShooterSettings.TOP_G_Y, ShooterSettings.TOP_G_CHASSIS),
                spot(top, ShooterSettings.TOP_H_X, ShooterSettings.TOP_H_Y, ShooterSettings.TOP_H_CHASSIS),
                spot(top, ShooterSettings.I_X, ShooterSettings.I_Y, ShooterSettings.I_CHASSIS),
                spot(top, ShooterSettings.J_X, ShooterSettings.J_Y, ShooterSettings.J_CHASSIS),
                spot(top, ShooterSettings.TOP_I_X, ShooterSettings.TOP_I_Y, ShooterSettings.TOP_I_CHASSIS),
                spot(top, ShooterSettings.TOP_J_X, ShooterSettings.TOP_J_Y, ShooterSettings.TOP_J_CHASSIS),
        };
    }

    /**
     * A measured spot of {@link ShooterSettings} as {x, y, heading}, or null when it has no
     * CHASSIS heading or lies on the other half of the field.
     */
    private static double[] spot(boolean top, double x, double y, double chassisHeadingDegrees) {
        if (Double.isNaN(chassisHeadingDegrees)
                || (y >= RobotConstants.Turret.SIDE_SWITCH_Y_INCHES) != top) {
            return null;
        }
        return new double[] {x, y, chassisHeadingDegrees};
    }

    private static double[] point(boolean tuned, double x, double y, double headingDegrees) {
        return tuned ? new double[] {x, y, headingDegrees} : null;
    }

    /** Calculated heading, correction and what the table is doing, for the Driver Station. */
    public static void addTelemetry(Telemetry telemetry, Pose pose, boolean top) {
        double calculated = Math.toDegrees(ChassisAligner.headingToHive(pose.x(), pose.y(), top));
        int tuned = 0;
        for (double[] point : points(top)) {
            if (point != null) {
                tuned++;
            }
        }
        if (isTuning()) {
            telemetry.addData("Align table", "TUNING: turning to %.1f deg (calculated %.1f)",
                    TUNING_HEADING_DEG, calculated);
        } else if (!ENABLED) {
            telemetry.addData("Align table", "OFF (calculated %.1f deg)", calculated);
        } else {
            telemetry.addData("Align table", "%s: calculated %.1f %+.1f correction (%d tuned points)",
                    top ? "TOP" : "BOTTOM", calculated, correctionDegrees(pose, top), tuned);
        }
    }
}
