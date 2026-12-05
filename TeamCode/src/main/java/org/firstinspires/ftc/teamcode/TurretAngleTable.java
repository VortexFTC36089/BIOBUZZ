package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Corrects the turret aim with angles tuned on the field: 3 spots in the bottom half and
 * 3 spots in the top half.
 *
 * <p>The turret already works out the angle to the hive from the robot's pose. At a tuned
 * spot you tell it the angle that really scores. The difference between the two is the
 * correction for that spot:
 *
 * <pre>
 * correction = tuned turret angle - calculated angle (at that spot's X, Y and heading)
 * turret angle = calculated angle (where the robot is now) + correction
 * </pre>
 *
 * Because only the difference is used, the turret keeps tracking the hive when the robot
 * turns or drives; the robot does not have to be at the heading it was tuned at.
 *
 * <ul>
 *    <li>Only the 3 spots on the aimed side of the field are used.</li>
 *    <li>On a tuned spot, the turret goes to exactly the angle tuned there.</li>
 *    <li>Between spots the corrections are blended, nearer spots counting more. The blend
 *        never goes beyond the smallest or largest tuned correction.</li>
 *    <li>1 tuned spot on a side: that correction everywhere on the side.</li>
 *    <li>No tuned spot on a side: the calculated angle, unchanged.</li>
 * </ul>
 *
 * <p>Angles are turret angles on the robot in degrees: 0 is straight ahead, + is
 * counterclockwise (left). Headings are field headings in degrees.
 *
 * <p>Tuning (Panels, {@code TurretAngleTable}), in Main TeleOp:
 * <ol>
 *    <li>Drive to a spot.</li>
 *    <li>Set {@link #TUNING_ANGLE_DEG} to the "calculated" angle on the Driver Station,
 *        then set {@link #TUNING_MODE} to true. The turret holds that angle (Gamepad 2
 *        Dpad Down if it is not in TRACKING).</li>
 *    <li>Change {@code TUNING_ANGLE_DEG} until the balls go in.</li>
 *    <li>Put the X, Y and heading shown on the Driver Station and that angle into a point
 *        of that half of the field, and set the point's {@code TUNED} to true.</li>
 *    <li>Set {@code TUNING_MODE} back to false.</li>
 * </ol>
 *
 * <p>Panels edits are NOT saved to this file and are lost when the Robot Controller app
 * restarts: when the points are right, copy them here.
 */
@Configurable
public final class TurretAngleTable {

    /** False ignores this table: the turret uses only the calculated angle. */
    @Sorter(sort = 0) public static boolean ENABLED = true;

    /** True makes a TRACKING turret hold {@link #TUNING_ANGLE_DEG} everywhere. */
    @Sorter(sort = 1) public static boolean TUNING_MODE = false;
    @Sorter(sort = 2) public static double TUNING_ANGLE_DEG = 0;

    // ---- Tuned spots. X and Y are Pedro field inches. ----
    // A point is ignored until its TUNED is true (0 degrees is a real angle).
    // TODO(team): tune all six on the robot (change X / Y to wherever you tune)

    // Bottom point 1: start position, back against the wall.
    @Sorter(sort = 10) public static boolean BOTTOM1_TUNED = false;
    @Sorter(sort = 11) public static double BOTTOM1_X = 56;
    @Sorter(sort = 12) public static double BOTTOM1_Y = 8;
    @Sorter(sort = 13) public static double BOTTOM1_HEADING_DEG = 90;
    @Sorter(sort = 14) public static double BOTTOM1_ANGLE_DEG = 0;

    // Bottom point 2: corner.
    @Sorter(sort = 20) public static boolean BOTTOM2_TUNED = false;
    @Sorter(sort = 21) public static double BOTTOM2_X = 25.4;
    @Sorter(sort = 22) public static double BOTTOM2_Y = 17.3;
    @Sorter(sort = 23) public static double BOTTOM2_HEADING_DEG = 55;
    @Sorter(sort = 24) public static double BOTTOM2_ANGLE_DEG = 0;

    // Bottom point 3: close to the hive.
    @Sorter(sort = 30) public static boolean BOTTOM3_TUNED = false;
    @Sorter(sort = 31) public static double BOTTOM3_X = 57;
    @Sorter(sort = 32) public static double BOTTOM3_Y = 35;
    @Sorter(sort = 33) public static double BOTTOM3_HEADING_DEG = 90;
    @Sorter(sort = 34) public static double BOTTOM3_ANGLE_DEG = 0;

    // Top point 1: against the top wall.
    @Sorter(sort = 40) public static boolean TOP1_TUNED = false;
    @Sorter(sort = 41) public static double TOP1_X = 60;
    @Sorter(sort = 42) public static double TOP1_Y = 136;
    @Sorter(sort = 43) public static double TOP1_HEADING_DEG = 270;
    @Sorter(sort = 44) public static double TOP1_ANGLE_DEG = 0;

    // Top point 2: corner.
    @Sorter(sort = 50) public static boolean TOP2_TUNED = false;
    @Sorter(sort = 51) public static double TOP2_X = 29.5;
    @Sorter(sort = 52) public static double TOP2_Y = 134;
    @Sorter(sort = 53) public static double TOP2_HEADING_DEG = 285;
    @Sorter(sort = 54) public static double TOP2_ANGLE_DEG = 0;

    // Top point 3: close to the hive.
    @Sorter(sort = 60) public static boolean TOP3_TUNED = false;
    @Sorter(sort = 61) public static double TOP3_X = 57;
    @Sorter(sort = 62) public static double TOP3_Y = 109;
    @Sorter(sort = 63) public static double TOP3_HEADING_DEG = 270;
    @Sorter(sort = 64) public static double TOP3_ANGLE_DEG = 0;

    /** Closer to a tuned spot than this counts as being on it. */
    private static final double ON_SPOT_INCHES = 0.01;

    private TurretAngleTable() {
        // Utility class.
    }

    /** @return true while the turret should hold {@link #TUNING_ANGLE_DEG} */
    public static boolean isTuning() {
        return ENABLED && TUNING_MODE;
    }

    /**
     * @param calculatedRadians turret angle worked out from the pose and the hive position
     * @param pose              where the robot is now
     * @param top               true when aiming at the top hive side
     * @return the turret angle to use, in radians within [-PI, PI]
     */
    public static double aimAngle(double calculatedRadians, Pose pose, boolean top) {
        if (!ENABLED) {
            return calculatedRadians;
        }
        double correction = Math.toRadians(correctionDegrees(pose, top));
        return AngleUnit.normalizeRadians(calculatedRadians + correction);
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
            double heading = Math.toRadians(point[2]);
            double correction = AngleUnit.normalizeDegrees(
                    point[3] - Math.toDegrees(calculatedAngle(pointX, pointY, heading, top)));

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
        // A bad pose must not reach the turret.
        return Double.isNaN(result) || Double.isInfinite(result) ? 0.0 : result;
    }

    /** The tuned spots of one half as {x, y, heading, angle}; null where not tuned. */
    private static double[][] points(boolean top) {
        if (top) {
            return new double[][] {
                    point(TOP1_TUNED, TOP1_X, TOP1_Y, TOP1_HEADING_DEG, TOP1_ANGLE_DEG),
                    point(TOP2_TUNED, TOP2_X, TOP2_Y, TOP2_HEADING_DEG, TOP2_ANGLE_DEG),
                    point(TOP3_TUNED, TOP3_X, TOP3_Y, TOP3_HEADING_DEG, TOP3_ANGLE_DEG),
            };
        }
        return new double[][] {
                point(BOTTOM1_TUNED, BOTTOM1_X, BOTTOM1_Y, BOTTOM1_HEADING_DEG, BOTTOM1_ANGLE_DEG),
                point(BOTTOM2_TUNED, BOTTOM2_X, BOTTOM2_Y, BOTTOM2_HEADING_DEG, BOTTOM2_ANGLE_DEG),
                point(BOTTOM3_TUNED, BOTTOM3_X, BOTTOM3_Y, BOTTOM3_HEADING_DEG, BOTTOM3_ANGLE_DEG),
        };
    }

    private static double[] point(boolean tuned, double x, double y,
                                  double headingDegrees, double angleDegrees) {
        return tuned ? new double[] {x, y, headingDegrees, angleDegrees} : null;
    }

    /**
     * The turret angle (radians) that geometry alone gives for a robot pose, the same way
     * {@link TurretSubsystem#update(Pose)} works it out.
     */
    private static double calculatedAngle(double x, double y, double headingRadians, boolean top) {
        double offsetX = RobotConstants.Turret.OFFSET_X_INCHES;
        double offsetY = RobotConstants.Turret.OFFSET_Y_INCHES;
        double cosH = Math.cos(headingRadians);
        double sinH = Math.sin(headingRadians);
        double pivotX = x + (offsetX * cosH - offsetY * sinH);
        double pivotY = y + (offsetX * sinH + offsetY * cosH);

        double targetX = top
                ? RobotConstants.Turret.TOP_TARGET_X_INCHES
                : RobotConstants.Turret.BOTTOM_TARGET_X_INCHES;
        double targetY = top
                ? RobotConstants.Turret.TOP_TARGET_Y_INCHES
                : RobotConstants.Turret.BOTTOM_TARGET_Y_INCHES;
        return AngleUnit.normalizeRadians(
                Math.atan2(targetY - pivotY, targetX - pivotX) - headingRadians);
    }

    /** Calculated angle, correction and what the table is doing, for the Driver Station. */
    public static void addTelemetry(Telemetry telemetry, Pose pose, boolean top) {
        double calculated = Math.toDegrees(calculatedAngle(pose.x(), pose.y(), pose.heading(), top));
        int tuned = 0;
        for (double[] point : points(top)) {
            if (point != null) {
                tuned++;
            }
        }
        if (isTuning()) {
            telemetry.addData("Turret table", "TUNING: holding %.1f deg (calculated %.1f)",
                    TUNING_ANGLE_DEG, calculated);
        } else if (!ENABLED) {
            telemetry.addData("Turret table", "OFF (calculated %.1f deg)", calculated);
        } else {
            telemetry.addData("Turret table", "%s: calculated %.1f %+.1f correction (%d of 3 points)",
                    top ? "TOP" : "BOTTOM", calculated, correctionDegrees(pose, top), tuned);
        }
    }
}
