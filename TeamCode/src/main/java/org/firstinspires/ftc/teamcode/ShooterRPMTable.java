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
 * to the hive is worked out. Between two tuned distances the RPM (and the Kp) follows a
 * straight line from one to the other, so every tuned spot gets exactly its tuned value.
 * Distances less than {@value #MIN_SPREAD_INCHES} inch apart are averaged into one.
 *
 * <p>The distance is measured from the turret pivot (the robot pose moved by the pivot
 * offset in {@link RobotConstants.Turret}), not from the robot's center, because the pivot
 * is where the shot starts. The pivot's place on the field depends on which way the robot
 * faces, which is why every point has a heading.
 *
 * <p>Closer than the nearest tuned spot, or farther than the farthest one, the value at
 * that end is held. It never guesses beyond what was tuned, so tune the nearest and the
 * farthest spots you shoot from.
 *
 * <p>A point's RPM and Kp count separately: 0 means "not tuned yet" and leaves that value out
 * of that curve only. The table's one Kp drives BOTH wheels, replacing the left and right
 * Kp in {@link OuttakeControllerConfig}. Those are used only while the table has no Kp, and by
 * code that does not use the table, such as the Ks Kv Kp tuner.
 *
 * <p>Tuning (Panels, {@code ShooterRPMTable}), in Main TeleOp:
 * <ol>
 *    <li>Set {@link #TUNING_MODE} to true. The flywheels now run at {@link #TUNING_RPM} with
 *        {@link #TUNING_KP}.</li>
 *    <li>Drive to a spot and change {@code TUNING_KP} and {@code TUNING_RPM} until the balls
 *        go in. Kp can shift the real wheel speed a little, so after changing it, check the
 *        RPM again.</li>
 *    <li>Put the X, Y and heading shown on the Driver Station, that RPM and that Kp into a spot
 *        in {@link ShooterSettings}.</li>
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
    /** Spot A: the field direction the turret points (degrees) when it scores. 0 or NaN = not measured. */
    public static double POINT1_TURRET_DEG = ShooterSettings.A_TURRET;

    // Point 2: Measured spot B (two runs: 1800-1880 and 1790-1825).
    public static double POINT2_X = ShooterSettings.B_X;
    public static double POINT2_Y = ShooterSettings.B_Y;
    public static double POINT2_HEADING_DEG = ShooterSettings.B_HEADING;
    public static double POINT2_RPM = ShooterSettings.B_RPM;
    public static double POINT2_KP = ShooterSettings.B_P;
    /** Spot B: the field direction the turret points (degrees) when it scores. 0 or NaN = not measured. */
    public static double POINT2_TURRET_DEG = ShooterSettings.B_TURRET;

    // Point 3: Measured spot C.
    public static double POINT3_X = ShooterSettings.C_X;
    public static double POINT3_Y = ShooterSettings.C_Y;
    public static double POINT3_HEADING_DEG = ShooterSettings.C_HEADING;
    public static double POINT3_RPM = ShooterSettings.C_RPM;
    public static double POINT3_KP = ShooterSettings.C_P;
    /** Spot C: the field direction the turret points (degrees) when it scores. 0 or NaN = not measured. */
    public static double POINT3_TURRET_DEG = ShooterSettings.C_TURRET;

    // Point 4: Measured spot D.
    public static double POINT4_X = ShooterSettings.D_X;
    public static double POINT4_Y = ShooterSettings.D_Y;
    public static double POINT4_HEADING_DEG = ShooterSettings.D_HEADING;
    public static double POINT4_RPM = ShooterSettings.D_RPM;
    public static double POINT4_KP = ShooterSettings.D_P;
    /** Spot D: the field direction the turret points (degrees) when it scores. 0 or NaN = not measured. */
    public static double POINT4_TURRET_DEG = ShooterSettings.D_TURRET;

    // Point 5: Measured spot E (the farthest).
    public static double POINT5_X = ShooterSettings.E_X;
    public static double POINT5_Y = ShooterSettings.E_Y;
    public static double POINT5_HEADING_DEG = ShooterSettings.E_HEADING;
    public static double POINT5_RPM = ShooterSettings.E_RPM;
    public static double POINT5_KP = ShooterSettings.E_P;
    /** Spot E: the field direction the turret points (degrees) when it scores. 0 or NaN = not measured. */
    public static double POINT5_TURRET_DEG = ShooterSettings.E_TURRET;

    // Point 6: Spare.
    public static double POINT6_X = ShooterSettings.F_X;
    public static double POINT6_Y = ShooterSettings.F_Y;
    public static double POINT6_HEADING_DEG = ShooterSettings.F_HEADING;
    public static double POINT6_RPM = ShooterSettings.F_RPM;
    public static double POINT6_KP = ShooterSettings.F_P;
    /** Spot F: the field direction the turret points (degrees) when it scores. 0 or NaN = not measured. */
    public static double POINT6_TURRET_DEG = ShooterSettings.F_TURRET;

    // Point 7: Spare.
    public static double POINT7_X = ShooterSettings.G_X;
    public static double POINT7_Y = ShooterSettings.G_Y;
    public static double POINT7_HEADING_DEG = ShooterSettings.G_HEADING;
    public static double POINT7_RPM = ShooterSettings.G_RPM;
    public static double POINT7_KP = ShooterSettings.G_P;
    /** Spot G: the field direction the turret points (degrees) when it scores. 0 or NaN = not measured. */
    public static double POINT7_TURRET_DEG = ShooterSettings.G_TURRET;

    // Point 8: Spare.
    public static double POINT8_X = ShooterSettings.H_X;
    public static double POINT8_Y = ShooterSettings.H_Y;
    public static double POINT8_HEADING_DEG = ShooterSettings.H_HEADING;
    public static double POINT8_RPM = ShooterSettings.H_RPM;
    public static double POINT8_KP = ShooterSettings.H_P;
    /** Spot H: the field direction the turret points (degrees) when it scores. 0 or NaN = not measured. */
    public static double POINT8_TURRET_DEG = ShooterSettings.H_TURRET;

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

    /** A value against distance: straight lines between the tuned points. */
    public static final class Curve {
        private final double[] distances;
        private final double[] values;
        public final int pointCount;

        private Curve(double[] distances, double[] values, int pointCount) {
            this.distances = distances;
            this.values = values;
            this.pointCount = pointCount;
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
                    double t = (distanceInches - distances[i - 1])
                            / (distances[i] - distances[i - 1]);
                    return values[i - 1] + t * (values[i] - values[i - 1]);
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
        boolean top = y >= RobotConstants.Turret.SIDE_SWITCH_Y_INCHES;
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

    /** The RPM curve through the tuned points as they are right now. */
    public static Curve rpmCurve() {
        return curveFor(RPM_COLUMN, RobotConstants.Outtake.TARGET_RPM);
    }

    /** The Kp curve. Its {@code pointCount} is 0 when no point has a Kp. */
    public static Curve kpCurve() {
        return curveFor(KP_COLUMN, 0.0);
    }

    private static Curve curveFor(int column, double fallback) {
        double[][] table = {
                {POINT1_X, POINT1_Y, POINT1_RPM, POINT1_KP, POINT1_HEADING_DEG},
                {POINT2_X, POINT2_Y, POINT2_RPM, POINT2_KP, POINT2_HEADING_DEG},
                {POINT3_X, POINT3_Y, POINT3_RPM, POINT3_KP, POINT3_HEADING_DEG},
                {POINT4_X, POINT4_Y, POINT4_RPM, POINT4_KP, POINT4_HEADING_DEG},
                {POINT5_X, POINT5_Y, POINT5_RPM, POINT5_KP, POINT5_HEADING_DEG},
                {POINT6_X, POINT6_Y, POINT6_RPM, POINT6_KP, POINT6_HEADING_DEG},
                {POINT7_X, POINT7_Y, POINT7_RPM, POINT7_KP, POINT7_HEADING_DEG},
                {POINT8_X, POINT8_Y, POINT8_RPM, POINT8_KP, POINT8_HEADING_DEG},
        };
        double[][] tuned = new double[table.length][];
        int count = 0;
        for (double[] point : table) {
            if (point[column] > 0.0) {
                double distance = distanceToHive(point[0], point[1],
                        Math.toRadians(point[HEADING_COLUMN]));
                tuned[count++] = new double[] {distance, point[column]};
            }
        }
        if (count == 0) {
            return new Curve(new double[] {0.0}, new double[] {fallback}, 0);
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
        return new Curve(Arrays.copyOf(distances, groups), Arrays.copyOf(values, groups), count);
    }

    /** @return the flywheel RPM to use with the robot at {@code pose} */
    public static double rpmFor(Pose pose) {
        if (!ENABLED) {
            return RobotConstants.Outtake.TARGET_RPM;
        }
        if (TUNING_MODE) {
            return clip(TUNING_RPM, MIN_RPM, MAX_RPM);
        }
        double distance = distanceToHive(pose.x(), pose.y(), pose.heading());
        double rpm = clip(rpmCurve().valueAt(distance), MIN_RPM, MAX_RPM);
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
            kp = kpCurve().valueAt(distance);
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

        telemetry.addData("RPM table", describe(rpmCurve(), "%.0f"));
        telemetry.addData("Kp table", describe(kpCurve(), "%.3f"));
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
