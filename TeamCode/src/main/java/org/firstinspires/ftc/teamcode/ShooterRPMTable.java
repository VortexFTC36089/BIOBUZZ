package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Arrays;
import java.util.Locale;

/**
 * Picks the flywheel RPM and Kp from the distance between the turret pivot and the hive.
 *
 * <p>You tune spots on the field: put the robot on a spot, find the RPM and Kp that score,
 * and enter the spot's X, Y, heading, RPM and Kp as a point. The distance from every point
 * to the hive is worked out. Every tuned spot gets exactly its tuned value. Between two tuned
 * distances the RPM follows a smooth curve through the spots ({@link #SMOOTH_BETWEEN_SPOTS};
 * the Kp follows a straight line). The curve never goes above the higher or below the lower
 * of the two spots it is between.
 * Distances less than {@value #MIN_SPREAD_INCHES} inch apart are averaged into one.
 *
 * <p>The distance is measured from the turret pivot (the robot pose moved by the pivot
 * offset in {@link RobotConstants.Turret}), not from the robot's center, because the pivot
 * is where the shot starts. The pivot's place on the field depends on which way the robot
 * faces, which is why every point has a heading.
 *
 * <p>Each half of the field has its own curve, made from the spots on that half (Y of 72 or
 * more is the top half, which shoots at the top hive side). A half with no tuned spot uses
 * the other half's spots.
 *
 * <p>Closer than the nearest tuned spot, or farther than the farthest one, the value at
 * that end is held. It never guesses beyond what was tuned, so tune the nearest and the
 * farthest spots you shoot from.
 *
 * <p>A point with an RPM of 0 is "not tuned yet" and is left out. A tuned point with a Kp of 0
 * is left out of the Kp curve only. The table's one Kp drives BOTH wheels, replacing the left
 * and right Kp in {@link OuttakeControllerConfig}. Those are used only while the table has no
 * Kp, and by code that does not use the table, such as the Ks Kv Kp tuner. The Kp does not
 * depend on the distance: {@link ShooterSettings#P} is the one value for every spot.
 *
 * <p>The easy way to tune the spots is the OpMode "Test: Shooter Point Tuner"
 * ({@link ShooterPointTuner}). By hand it goes like this:
 *
 * <p>Tuning (Panels, {@code ShooterRPMTable}), in Main TeleOp:
 * <ol>
 *    <li>Set {@link #TUNING_MODE} to true. The flywheels now run at {@link #TUNING_RPM} with
 *        {@link #TUNING_KP}.</li>
 *    <li>Drive to a spot and change {@code TUNING_RPM} until the balls go in. Find the lowest
 *        and the highest RPM that score a full volley and take the middle.</li>
 *    <li>Put the X, Y and heading shown on the Driver Station and that RPM into a spot in
 *        {@link ShooterSettings}.</li>
 *    <li>Set {@code TUNING_MODE} back to false.</li>
 * </ol>
 *
 * <p>Panels edits are NOT saved to this file and are lost when the Robot Controller app
 * restarts: when the points are right, copy them into {@link ShooterSettings}.
 */
@Configurable
public final class ShooterRPMTable {

    /**
     * False ignores this table: always {@link RobotConstants.Outtake#TARGET_RPM} and the Kp
     * in {@link OuttakeControllerConfig}.
     */
    public static boolean ENABLED = true;

    /**
     * True joins the tuned RPMs with a smooth curve, false with straight lines. Both go
     * exactly through every tuned spot. The smooth curve is closer to the truth where the
     * RPM changes fast from one spot to the next (close to the hive); where the RPM changes
     * slowly the two are within a few RPM of each other.
     */
    public static boolean SMOOTH_BETWEEN_SPOTS = true;

    /** True runs the flywheels at {@link #TUNING_RPM} and {@link #TUNING_KP} everywhere. */
    public static boolean TUNING_MODE = false;
    public static double TUNING_RPM = 1850;
    /** Volts per RPM of error, for both wheels. 0 uses {@link OuttakeControllerConfig}. */
    public static double TUNING_KP = 0.02;

    // ---- Tuned spots. X and Y are Pedro field inches, headings are field degrees. ----
    // The values come from ShooterSettings: change them there.
    // HEADING_DEG is the way the robot faced when the spot was tuned.
    // Points 1 to 5 were measured on the robot with the hive's first up cell (side A).
    // RPM is the middle of the lowest-to-highest RPM that scored.
    // KP is in volts per RPM of error. An RPM or KP of 0 = not tuned yet (ignored).

    // Point 1: Measured spot A.
    public static double POINT1_X = ShooterSettings.A_X;
    public static double POINT1_Y = ShooterSettings.A_Y;
    public static double POINT1_HEADING_DEG = ShooterSettings.A_HEADING;
    public static double POINT1_RPM = ShooterSettings.A_RPM;
    public static double POINT1_KP = ShooterSettings.A_P;

    // Point 2: Measured spot B (two runs: 1800-1880 and 1790-1825).
    public static double POINT2_X = ShooterSettings.B_X;
    public static double POINT2_Y = ShooterSettings.B_Y;
    public static double POINT2_HEADING_DEG = ShooterSettings.B_HEADING;
    public static double POINT2_RPM = ShooterSettings.B_RPM;
    public static double POINT2_KP = ShooterSettings.B_P;

    // Point 3: Measured spot C.
    public static double POINT3_X = ShooterSettings.C_X;
    public static double POINT3_Y = ShooterSettings.C_Y;
    public static double POINT3_HEADING_DEG = ShooterSettings.C_HEADING;
    public static double POINT3_RPM = ShooterSettings.C_RPM;
    public static double POINT3_KP = ShooterSettings.C_P;

    // Point 4: Measured spot D.
    public static double POINT4_X = ShooterSettings.D_X;
    public static double POINT4_Y = ShooterSettings.D_Y;
    public static double POINT4_HEADING_DEG = ShooterSettings.D_HEADING;
    public static double POINT4_RPM = ShooterSettings.D_RPM;
    public static double POINT4_KP = ShooterSettings.D_P;

    // Point 5: Measured spot E (the farthest).
    public static double POINT5_X = ShooterSettings.E_X;
    public static double POINT5_Y = ShooterSettings.E_Y;
    public static double POINT5_HEADING_DEG = ShooterSettings.E_HEADING;
    public static double POINT5_RPM = ShooterSettings.E_RPM;
    public static double POINT5_KP = ShooterSettings.E_P;

    // Point 6: Spare.
    public static double POINT6_X = ShooterSettings.F_X;
    public static double POINT6_Y = ShooterSettings.F_Y;
    public static double POINT6_HEADING_DEG = ShooterSettings.F_HEADING;
    public static double POINT6_RPM = ShooterSettings.F_RPM;
    public static double POINT6_KP = ShooterSettings.F_P;

    // Point 7: Spare.
    public static double POINT7_X = ShooterSettings.G_X;
    public static double POINT7_Y = ShooterSettings.G_Y;
    public static double POINT7_HEADING_DEG = ShooterSettings.G_HEADING;
    public static double POINT7_RPM = ShooterSettings.G_RPM;
    public static double POINT7_KP = ShooterSettings.G_P;

    // Point 8: Spare.
    public static double POINT8_X = ShooterSettings.H_X;
    public static double POINT8_Y = ShooterSettings.H_Y;
    public static double POINT8_HEADING_DEG = ShooterSettings.H_HEADING;
    public static double POINT8_RPM = ShooterSettings.H_RPM;
    public static double POINT8_KP = ShooterSettings.H_P;

    // Points 9 to 16: the top half spots (see ShooterSettings).

    // Point 9: Top copy of spot A.
    public static double POINT9_X = ShooterSettings.TOP_A_X;
    public static double POINT9_Y = ShooterSettings.TOP_A_Y;
    public static double POINT9_HEADING_DEG = ShooterSettings.TOP_A_HEADING;
    public static double POINT9_RPM = ShooterSettings.TOP_A_RPM;
    public static double POINT9_KP = ShooterSettings.TOP_A_P;

    // Point 10: Top copy of spot B.
    public static double POINT10_X = ShooterSettings.TOP_B_X;
    public static double POINT10_Y = ShooterSettings.TOP_B_Y;
    public static double POINT10_HEADING_DEG = ShooterSettings.TOP_B_HEADING;
    public static double POINT10_RPM = ShooterSettings.TOP_B_RPM;
    public static double POINT10_KP = ShooterSettings.TOP_B_P;

    // Point 11: Top copy of spot C.
    public static double POINT11_X = ShooterSettings.TOP_C_X;
    public static double POINT11_Y = ShooterSettings.TOP_C_Y;
    public static double POINT11_HEADING_DEG = ShooterSettings.TOP_C_HEADING;
    public static double POINT11_RPM = ShooterSettings.TOP_C_RPM;
    public static double POINT11_KP = ShooterSettings.TOP_C_P;

    // Point 12: Top copy of spot D.
    public static double POINT12_X = ShooterSettings.TOP_D_X;
    public static double POINT12_Y = ShooterSettings.TOP_D_Y;
    public static double POINT12_HEADING_DEG = ShooterSettings.TOP_D_HEADING;
    public static double POINT12_RPM = ShooterSettings.TOP_D_RPM;
    public static double POINT12_KP = ShooterSettings.TOP_D_P;

    // Point 13: Top copy of spot E (the farthest).
    public static double POINT13_X = ShooterSettings.TOP_E_X;
    public static double POINT13_Y = ShooterSettings.TOP_E_Y;
    public static double POINT13_HEADING_DEG = ShooterSettings.TOP_E_HEADING;
    public static double POINT13_RPM = ShooterSettings.TOP_E_RPM;
    public static double POINT13_KP = ShooterSettings.TOP_E_P;

    // Points 14 to 16: more top half spots.

    // Point 14: Top spot F.
    public static double POINT14_X = ShooterSettings.TOP_F_X;
    public static double POINT14_Y = ShooterSettings.TOP_F_Y;
    public static double POINT14_HEADING_DEG = ShooterSettings.TOP_F_HEADING;
    public static double POINT14_RPM = ShooterSettings.TOP_F_RPM;
    public static double POINT14_KP = ShooterSettings.TOP_F_P;

    // Point 15: Top spot G.
    public static double POINT15_X = ShooterSettings.TOP_G_X;
    public static double POINT15_Y = ShooterSettings.TOP_G_Y;
    public static double POINT15_HEADING_DEG = ShooterSettings.TOP_G_HEADING;
    public static double POINT15_RPM = ShooterSettings.TOP_G_RPM;
    public static double POINT15_KP = ShooterSettings.TOP_G_P;

    // Point 16: Top spot H.
    public static double POINT16_X = ShooterSettings.TOP_H_X;
    public static double POINT16_Y = ShooterSettings.TOP_H_Y;
    public static double POINT16_HEADING_DEG = ShooterSettings.TOP_H_HEADING;
    public static double POINT16_RPM = ShooterSettings.TOP_H_RPM;
    public static double POINT16_KP = ShooterSettings.TOP_H_P;

    // Points 17 to 20: the extra spots I and J of each half.

    // Point 17: Extra bottom spot I.
    public static double POINT17_X = ShooterSettings.I_X;
    public static double POINT17_Y = ShooterSettings.I_Y;
    public static double POINT17_HEADING_DEG = ShooterSettings.I_HEADING;
    public static double POINT17_RPM = ShooterSettings.I_RPM;
    public static double POINT17_KP = ShooterSettings.I_P;

    // Point 18: Extra bottom spot J.
    public static double POINT18_X = ShooterSettings.J_X;
    public static double POINT18_Y = ShooterSettings.J_Y;
    public static double POINT18_HEADING_DEG = ShooterSettings.J_HEADING;
    public static double POINT18_RPM = ShooterSettings.J_RPM;
    public static double POINT18_KP = ShooterSettings.J_P;

    // Point 19: Extra top spot I.
    public static double POINT19_X = ShooterSettings.TOP_I_X;
    public static double POINT19_Y = ShooterSettings.TOP_I_Y;
    public static double POINT19_HEADING_DEG = ShooterSettings.TOP_I_HEADING;
    public static double POINT19_RPM = ShooterSettings.TOP_I_RPM;
    public static double POINT19_KP = ShooterSettings.TOP_I_P;

    // Point 20: Extra top spot J.
    public static double POINT20_X = ShooterSettings.TOP_J_X;
    public static double POINT20_Y = ShooterSettings.TOP_J_Y;
    public static double POINT20_HEADING_DEG = ShooterSettings.TOP_J_HEADING;
    public static double POINT20_RPM = ShooterSettings.TOP_J_RPM;
    public static double POINT20_KP = ShooterSettings.TOP_J_P;

    /** The table never asks for less than this, whatever the points say. */
    public static double MIN_RPM = ShooterSettings.MIN_RPM;
    /** The table never asks for more than this, whatever the points say. */
    public static double MAX_RPM = ShooterSettings.MAX_RPM;

    private static final double MIN_SPREAD_INCHES = 1.0;

    private static final int RPM_COLUMN = 2;
    private static final int KP_COLUMN = 3;
    private static final int HEADING_COLUMN = 4;

    private ShooterRPMTable() {
        // Utility class.
    }

    /**
     * A value against distance, through the tuned points: straight lines between them, or a
     * smooth curve that never overshoots them.
     */
    public static final class Curve {
        private final double[] distances;
        private final double[] values;
        /** Slope of the smooth curve at each point, or null for straight lines. */
        private final double[] slopes;
        public final int pointCount;

        private Curve(double[] distances, double[] values, int pointCount, boolean smooth) {
            this.distances = distances;
            this.values = values;
            this.pointCount = pointCount;
            // Two points or fewer: a straight line is all there is.
            this.slopes = smooth && distances.length >= 3 ? smoothSlopes(distances, values) : null;
        }

        /**
         * Slopes for a monotone cubic curve (Fritsch-Carlson): flat at a point that is higher
         * or lower than both its neighbours, so the curve stays between neighbouring points.
         */
        private static double[] smoothSlopes(double[] x, double[] y) {
            int n = x.length;
            double[] width = new double[n - 1];
            double[] rise = new double[n - 1];
            for (int i = 0; i < n - 1; i++) {
                width[i] = x[i + 1] - x[i];
                rise[i] = (y[i + 1] - y[i]) / width[i];
            }
            double[] slope = new double[n];
            slope[0] = rise[0];
            slope[n - 1] = rise[n - 2];
            for (int i = 1; i < n - 1; i++) {
                if (rise[i - 1] * rise[i] > 0.0) {
                    double w1 = 2.0 * width[i] + width[i - 1];
                    double w2 = width[i] + 2.0 * width[i - 1];
                    slope[i] = (w1 + w2) / (w1 / rise[i - 1] + w2 / rise[i]);
                }
            }
            return slope;
        }

        /** @return the value at a distance, held at the end values outside the tuned range */
        public double valueAt(double distanceInches) {
            if (Double.isNaN(distanceInches)) {
                return Double.NaN;
            }
            int last = distances.length - 1;
            if (distanceInches <= distances[0]) {
                return values[0];
            }
            for (int i = 1; i <= last; i++) {
                if (distanceInches <= distances[i]) {
                    double width = distances[i] - distances[i - 1];
                    double t = (distanceInches - distances[i - 1]) / width;
                    if (slopes == null) {
                        return values[i - 1] + t * (values[i] - values[i - 1]);
                    }
                    double t2 = t * t;
                    double t3 = t2 * t;
                    return (2.0 * t3 - 3.0 * t2 + 1.0) * values[i - 1]
                            + (t3 - 2.0 * t2 + t) * width * slopes[i - 1]
                            + (-2.0 * t3 + 3.0 * t2) * values[i]
                            + (t3 - t2) * width * slopes[i];
                }
            }
            return values[last];
        }
    }

    /**
     * Distance in inches from the turret pivot to the hive side on the robot's half of the
     * field, for a robot at a field position and heading. Uses the same hive coordinates
     * and pivot offset as the turret, in {@link RobotConstants.Turret}.
     */
    public static double distanceToHive(double x, double y, double headingRadians) {
        boolean top = isTopHalf(y);
        double offsetX = RobotConstants.Turret.OFFSET_X_INCHES;
        double offsetY = RobotConstants.Turret.OFFSET_Y_INCHES;
        double cosH = Math.cos(headingRadians);
        double sinH = Math.sin(headingRadians);
        double pivotX = x + (offsetX * cosH - offsetY * sinH);
        double pivotY = y + (offsetX * sinH + offsetY * cosH);
        double hiveX = top
                ? RobotConstants.Turret.TOP_TARGET_X_INCHES
                : RobotConstants.Turret.BOTTOM_TARGET_X_INCHES;
        double hiveY = top
                ? RobotConstants.Turret.TOP_TARGET_Y_INCHES
                : RobotConstants.Turret.BOTTOM_TARGET_Y_INCHES;
        return Math.hypot(hiveX - pivotX, hiveY - pivotY);
    }

    /** @return true when a field Y is on the top half, where the top hive side is the target */
    private static boolean isTopHalf(double y) {
        return y >= RobotConstants.Turret.SIDE_SWITCH_Y_INCHES;
    }

    /** The RPM curve of one half of the field, through its tuned points as they are right now. */
    public static Curve rpmCurve(boolean top) {
        return curveFor(RPM_COLUMN, RobotConstants.Outtake.TARGET_RPM, top);
    }

    /** The Kp curve of one half of the field. Its {@code pointCount} is 0 when no point has a Kp. */
    public static Curve kpCurve(boolean top) {
        return curveFor(KP_COLUMN, 0.0, top);
    }

    /**
     * The curve of one half of the field, from the points on that half only. A half with no
     * tuned point uses the other half's points: the curve goes by distance to the hive, and
     * the two hive sides are mirror images of each other.
     */
    private static Curve curveFor(int column, double fallback, boolean top) {
        double[][] table = {
                {POINT1_X, POINT1_Y, POINT1_RPM, POINT1_KP, POINT1_HEADING_DEG},
                {POINT2_X, POINT2_Y, POINT2_RPM, POINT2_KP, POINT2_HEADING_DEG},
                {POINT3_X, POINT3_Y, POINT3_RPM, POINT3_KP, POINT3_HEADING_DEG},
                {POINT4_X, POINT4_Y, POINT4_RPM, POINT4_KP, POINT4_HEADING_DEG},
                {POINT5_X, POINT5_Y, POINT5_RPM, POINT5_KP, POINT5_HEADING_DEG},
                {POINT6_X, POINT6_Y, POINT6_RPM, POINT6_KP, POINT6_HEADING_DEG},
                {POINT7_X, POINT7_Y, POINT7_RPM, POINT7_KP, POINT7_HEADING_DEG},
                {POINT8_X, POINT8_Y, POINT8_RPM, POINT8_KP, POINT8_HEADING_DEG},
                {POINT9_X, POINT9_Y, POINT9_RPM, POINT9_KP, POINT9_HEADING_DEG},
                {POINT10_X, POINT10_Y, POINT10_RPM, POINT10_KP, POINT10_HEADING_DEG},
                {POINT11_X, POINT11_Y, POINT11_RPM, POINT11_KP, POINT11_HEADING_DEG},
                {POINT12_X, POINT12_Y, POINT12_RPM, POINT12_KP, POINT12_HEADING_DEG},
                {POINT13_X, POINT13_Y, POINT13_RPM, POINT13_KP, POINT13_HEADING_DEG},
                {POINT14_X, POINT14_Y, POINT14_RPM, POINT14_KP, POINT14_HEADING_DEG},
                {POINT15_X, POINT15_Y, POINT15_RPM, POINT15_KP, POINT15_HEADING_DEG},
                {POINT16_X, POINT16_Y, POINT16_RPM, POINT16_KP, POINT16_HEADING_DEG},
                {POINT17_X, POINT17_Y, POINT17_RPM, POINT17_KP, POINT17_HEADING_DEG},
                {POINT18_X, POINT18_Y, POINT18_RPM, POINT18_KP, POINT18_HEADING_DEG},
                {POINT19_X, POINT19_Y, POINT19_RPM, POINT19_KP, POINT19_HEADING_DEG},
                {POINT20_X, POINT20_Y, POINT20_RPM, POINT20_KP, POINT20_HEADING_DEG},
        };
        // Only the RPM is smoothed: the Kp is the same at every spot.
        boolean smooth = SMOOTH_BETWEEN_SPOTS && column == RPM_COLUMN;
        Curve curve = curveFromHalf(table, column, top, smooth);
        if (curve == null) {
            curve = curveFromHalf(table, column, !top, smooth);
        }
        return curve != null
                ? curve : new Curve(new double[] {0.0}, new double[] {fallback}, 0, false);
    }

    /** @return the curve through the tuned points on one half, or null when it has none */
    private static Curve curveFromHalf(double[][] table, int column, boolean top, boolean smooth) {
        double[][] tuned = new double[table.length][];
        int count = 0;
        for (double[] point : table) {
            // A spot with no RPM has not been measured: its place is not a real one, so it
            // is left out of the Kp curve too.
            if (point[column] > 0.0 && point[RPM_COLUMN] > 0.0 && isTopHalf(point[1]) == top) {
                double distance = distanceToHive(point[0], point[1],
                        Math.toRadians(point[HEADING_COLUMN]));
                tuned[count++] = new double[] {distance, point[column]};
            }
        }
        if (count == 0) {
            return null;
        }
        Arrays.sort(tuned, 0, count, (first, second) -> Double.compare(first[0], second[0]));

        // Spots at almost the same distance are averaged, otherwise the line between them
        // would be nearly vertical.
        double[] distances = new double[count];
        double[] values = new double[count];
        int groups = 0;
        int start = 0;
        for (int i = 1; i <= count; i++) {
            if (i == count || tuned[i][0] - tuned[start][0] >= MIN_SPREAD_INCHES) {
                for (int j = start; j < i; j++) {
                    distances[groups] += tuned[j][0] / (i - start);
                    values[groups] += tuned[j][1] / (i - start);
                }
                groups++;
                start = i;
            }
        }
        return new Curve(Arrays.copyOf(distances, groups), Arrays.copyOf(values, groups), count,
                smooth);
    }

    /** @return the flywheel RPM to use with the robot at {@code pose} */
    public static double rpmFor(Pose pose) {
        if (!ENABLED) {
            return RobotConstants.Outtake.TARGET_RPM;
        }
        if (TUNING_MODE) {
            return clip(TUNING_RPM, MIN_RPM, MAX_RPM);
        }
        return tunedRpmAt(pose);
    }

    /**
     * @return the RPM the tuned spots give with the robot at {@code pose}, also while
     *         {@link #TUNING_MODE} is on or the table is switched off
     */
    public static double tunedRpmAt(Pose pose) {
        double distance = distanceToHive(pose.x(), pose.y(), pose.heading());
        double rpm = clip(rpmCurve(isTopHalf(pose.y())).valueAt(distance), MIN_RPM, MAX_RPM);
        // A bad pose must not reach the flywheels.
        return Double.isNaN(rpm) || Double.isInfinite(rpm)
                ? RobotConstants.Outtake.TARGET_RPM : rpm;
    }

    /**
     * @return the Kp for both wheels with the robot at {@code pose}, or 0 when the values in
     *         {@link OuttakeControllerConfig} should be used
     */
    public static double kpFor(Pose pose) {
        if (!ENABLED) {
            return 0.0;
        }
        double kp;
        if (TUNING_MODE) {
            kp = TUNING_KP;
        } else {
            double distance = distanceToHive(pose.x(), pose.y(), pose.heading());
            kp = kpCurve(isTopHalf(pose.y())).valueAt(distance);
        }
        // Only a usable gain may reach the controller (NaN fails this comparison too).
        return kp > 0.0 && !Double.isInfinite(kp) ? kp : 0.0;
    }

    /** Distance, RPM, Kp and tuned points for the Driver Station. */
    public static void addTelemetry(Telemetry telemetry, Pose pose) {
        String source = !ENABLED ? "fixed TARGET_RPM"
                : TUNING_MODE ? "TUNING_RPM" : "from table";
        telemetry.addData("Hive distance (in)", "%.1f", distanceToHive(pose.x(), pose.y(), pose.heading()));
        telemetry.addData("Shooter RPM", "%.0f (%s)", rpmFor(pose), source);

        double kp = kpFor(pose);
        if (kp > 0.0) {
            telemetry.addData("Shooter Kp", "%.5f (%s)", kp,
                    TUNING_MODE ? "TUNING_KP" : "from table");
        } else {
            telemetry.addData("Shooter Kp", "controller config, L %.5f / R %.5f",
                    OuttakeControllerConfig.LEFT_KP_VOLTS_PER_RPM,
                    OuttakeControllerConfig.RIGHT_KP_VOLTS_PER_RPM);
        }

        boolean top = isTopHalf(pose.y());
        String half = top ? "TOP" : "BOTTOM";
        telemetry.addData("RPM table (" + half + ")", describe(rpmCurve(top), "%.0f"));
        telemetry.addData("Kp table (" + half + ")", describe(kpCurve(top), "%.3f"));
    }

    private static String describe(Curve curve, String valueFormat) {
        if (curve.pointCount == 0) {
            return "no tuned points";
        }
        StringBuilder text = new StringBuilder();
        for (int i = 0; i < curve.distances.length; i++) {
            text.append(String.format(Locale.US, "%.0fin=" + valueFormat + "  ",
                    curve.distances[i], curve.values[i]));
        }
        return text.toString().trim();
    }

    private static double clip(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }
}
