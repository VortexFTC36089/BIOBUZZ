package org.firstinspires.ftc.teamcode.homing;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.outtake.ShooterSettings;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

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
 *    <li>Only the spots on the aimed side of the field are used: the 3 points below plus the
 *        measured spots A to H of {@link ShooterSettings} that have a TURRET direction (field
 *        degrees, from the measurement sheet; edit them in {@code ShooterSettings.java}).
 *        The top half has its own copies of the bottom spots there (TOP_A to TOP_E).</li>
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

    /**
     * 0 (default): the top half uses its own spots, the TOP_A to TOP_E copies in
     * {@link ShooterSettings}. Those are the bottom spots mirrored across the middle line
     * (Y = 72), which is the same as -1 here, and each one can be tuned on its own.
     *
     * <p>Not 0: the bottom spots A to H are ALSO placed on the top half at the mirrored place
     * (same X, Y = 144 - Y, heading mirrored), on top of the TOP spots, and this is how much
     * of each bottom correction they carry: 1 = the same correction in turret degrees (right
     * if the bottom error comes from the robot, e.g. the turret zero), -1 = the opposite sign
     * (right if it comes from the field, e.g. a hive position). Use it only with the TURRET
     * of the TOP spots set to NOT_MEASURED, otherwise both count. Test it live in Panels.
     */
    @Sorter(sort = 3) public static double TOP_MIRROR_SIGN = 0;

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

    /**
     * The correction (degrees) of ONE spot on its own: the turret angle tuned there minus the
     * angle calculated there. Main TeleOp uses it while the robot is near a shot spot, in
     * place of the blend of all the spots.
     *
     * @param x              spot X, Pedro field inches
     * @param y              spot Y, Pedro field inches (72 or more is the top half)
     * @param headingDegrees field heading the robot had when the spot was tuned
     * @param fieldDegrees   direction the turret pointed when the balls scored, field degrees
     * @return the correction, or NaN when {@code fieldDegrees} is NaN (not measured)
     */
    public static double spotCorrectionDegrees(double x, double y, double headingDegrees,
                                               double fieldDegrees) {
        if (Double.isNaN(fieldDegrees)) {
            return Double.NaN;
        }
        boolean top = y >= RobotConstants.Turret.SIDE_SWITCH_Y_INCHES;
        double calculated = Math.toDegrees(
                calculatedAngle(x, y, Math.toRadians(headingDegrees), top));
        return AngleUnit.normalizeDegrees(fieldDegrees - headingDegrees - calculated);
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

    /**
     * The tuned spots of one half as {x, y, heading, angle}; null where not tuned. These are
     * the 3 points of this file plus the measured spots of {@link ShooterSettings} that have a
     * TURRET direction and lie on this half.
     */
    private static double[][] points(boolean top) {
        double[][] own = top
                ? new double[][] {
                        point(TOP1_TUNED, TOP1_X, TOP1_Y, TOP1_HEADING_DEG, TOP1_ANGLE_DEG),
                        point(TOP2_TUNED, TOP2_X, TOP2_Y, TOP2_HEADING_DEG, TOP2_ANGLE_DEG),
                        point(TOP3_TUNED, TOP3_X, TOP3_Y, TOP3_HEADING_DEG, TOP3_ANGLE_DEG),
                }
                : new double[][] {
                        point(BOTTOM1_TUNED, BOTTOM1_X, BOTTOM1_Y, BOTTOM1_HEADING_DEG, BOTTOM1_ANGLE_DEG),
                        point(BOTTOM2_TUNED, BOTTOM2_X, BOTTOM2_Y, BOTTOM2_HEADING_DEG, BOTTOM2_ANGLE_DEG),
                        point(BOTTOM3_TUNED, BOTTOM3_X, BOTTOM3_Y, BOTTOM3_HEADING_DEG, BOTTOM3_ANGLE_DEG),
                };
        double[][] spots = {
                spot(top, ShooterSettings.A_X, ShooterSettings.A_Y, ShooterSettings.A_HEADING, ShooterSettings.A_TURRET),
                spot(top, ShooterSettings.B_X, ShooterSettings.B_Y, ShooterSettings.B_HEADING, ShooterSettings.B_TURRET),
                spot(top, ShooterSettings.C_X, ShooterSettings.C_Y, ShooterSettings.C_HEADING, ShooterSettings.C_TURRET),
                spot(top, ShooterSettings.D_X, ShooterSettings.D_Y, ShooterSettings.D_HEADING, ShooterSettings.D_TURRET),
                spot(top, ShooterSettings.E_X, ShooterSettings.E_Y, ShooterSettings.E_HEADING, ShooterSettings.E_TURRET),
                spot(top, ShooterSettings.F_X, ShooterSettings.F_Y, ShooterSettings.F_HEADING, ShooterSettings.F_TURRET),
                spot(top, ShooterSettings.G_X, ShooterSettings.G_Y, ShooterSettings.G_HEADING, ShooterSettings.G_TURRET),
                spot(top, ShooterSettings.H_X, ShooterSettings.H_Y, ShooterSettings.H_HEADING, ShooterSettings.H_TURRET),
                spot(top, ShooterSettings.TOP_A_X, ShooterSettings.TOP_A_Y, ShooterSettings.TOP_A_HEADING, ShooterSettings.TOP_A_TURRET),
                spot(top, ShooterSettings.TOP_B_X, ShooterSettings.TOP_B_Y, ShooterSettings.TOP_B_HEADING, ShooterSettings.TOP_B_TURRET),
                spot(top, ShooterSettings.TOP_C_X, ShooterSettings.TOP_C_Y, ShooterSettings.TOP_C_HEADING, ShooterSettings.TOP_C_TURRET),
                spot(top, ShooterSettings.TOP_D_X, ShooterSettings.TOP_D_Y, ShooterSettings.TOP_D_HEADING, ShooterSettings.TOP_D_TURRET),
                spot(top, ShooterSettings.TOP_E_X, ShooterSettings.TOP_E_Y, ShooterSettings.TOP_E_HEADING, ShooterSettings.TOP_E_TURRET),
        };
        double[][] mirrored = !top ? new double[0][] : new double[][] {
                mirroredSpot(ShooterSettings.A_X, ShooterSettings.A_Y, ShooterSettings.A_HEADING, ShooterSettings.A_TURRET),
                mirroredSpot(ShooterSettings.B_X, ShooterSettings.B_Y, ShooterSettings.B_HEADING, ShooterSettings.B_TURRET),
                mirroredSpot(ShooterSettings.C_X, ShooterSettings.C_Y, ShooterSettings.C_HEADING, ShooterSettings.C_TURRET),
                mirroredSpot(ShooterSettings.D_X, ShooterSettings.D_Y, ShooterSettings.D_HEADING, ShooterSettings.D_TURRET),
                mirroredSpot(ShooterSettings.E_X, ShooterSettings.E_Y, ShooterSettings.E_HEADING, ShooterSettings.E_TURRET),
                mirroredSpot(ShooterSettings.F_X, ShooterSettings.F_Y, ShooterSettings.F_HEADING, ShooterSettings.F_TURRET),
                mirroredSpot(ShooterSettings.G_X, ShooterSettings.G_Y, ShooterSettings.G_HEADING, ShooterSettings.G_TURRET),
                mirroredSpot(ShooterSettings.H_X, ShooterSettings.H_Y, ShooterSettings.H_HEADING, ShooterSettings.H_TURRET),
        };
        double[][] all = new double[own.length + spots.length + mirrored.length][];
        System.arraycopy(own, 0, all, 0, own.length);
        System.arraycopy(spots, 0, all, own.length, spots.length);
        System.arraycopy(mirrored, 0, all, own.length + spots.length, mirrored.length);
        return all;
    }

    /**
     * A bottom-half spot of {@link ShooterSettings} mirrored to the top half, as
     * {x, y, heading, turret angle}, or null when it has no TURRET value, lies on the top half
     * or {@link #TOP_MIRROR_SIGN} is 0. The top angle is the angle calculated at the mirrored
     * place plus the bottom spot's correction times {@link #TOP_MIRROR_SIGN}.
     */
    private static double[] mirroredSpot(double x, double y, double headingDegrees,
                                         double fieldDegrees) {
        double sideY = RobotConstants.Turret.SIDE_SWITCH_Y_INCHES;
        if (TOP_MIRROR_SIGN == 0 || Double.isNaN(fieldDegrees) || y >= sideY) {
            return null;
        }
        double tunedAngle = AngleUnit.normalizeDegrees(fieldDegrees - headingDegrees);
        double bottomCalculated = Math.toDegrees(
                calculatedAngle(x, y, Math.toRadians(headingDegrees), false));
        double correction = AngleUnit.normalizeDegrees(tunedAngle - bottomCalculated)
                * TOP_MIRROR_SIGN;

        double mirroredY = 2.0 * sideY - y;
        double mirroredHeading = AngleUnit.normalizeDegrees(-headingDegrees);
        double topCalculated = Math.toDegrees(
                calculatedAngle(x, mirroredY, Math.toRadians(mirroredHeading), true));
        return new double[] {x, mirroredY, mirroredHeading,
                AngleUnit.normalizeDegrees(topCalculated + correction)};
    }

    /**
     * A measured spot of {@link ShooterSettings} as {x, y, heading, turret angle on the robot},
     * or null when it has no TURRET value or lies on the other half of the field. The sheet
     * gives the direction in field degrees; the turret angle is that minus the heading.
     */
    private static double[] spot(boolean top, double x, double y, double headingDegrees,
                                 double fieldDegrees) {
        if (Double.isNaN(fieldDegrees) || (y >= RobotConstants.Turret.SIDE_SWITCH_Y_INCHES) != top) {
            return null;
        }
        return new double[] {x, y, headingDegrees,
                AngleUnit.normalizeDegrees(fieldDegrees - headingDegrees)};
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
            telemetry.addData("Turret table", "%s: calculated %.1f %+.1f correction (%d tuned points)",
                    top ? "TOP" : "BOTTOM", calculated, correctionDegrees(pose, top), tuned);
        }
    }
}
