package org.firstinspires.ftc.teamcode.shooter;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;
import com.qualcomm.robotcore.util.RobotLog;

/**
 * Physics-based shooter setpoint calculator.
 *
 * <p>Uses 2D projectile kinematics to work out how fast the flywheel has to spin to land a
 * POLLEN in the Red or Blue HIVE CELL from the robot's current field position.
 *
 * <p>Shot model:
 * <ol>
 *   <li>The POLLEN leaves the two counter-rotating flywheels travelling straight up at {@code vShooter}.</li>
 *   <li>It climbs {@link #DEFLECTOR_GAP_IN} inches (losing speed to gravity) and hits the
 *       deflector plate, which redirects it to {@link #LAUNCH_ANGLE_DEG} above horizontal
 *       at speed {@code v0}.</li>
 *   <li>From there it is a plain ballistic arc to the HIVE center.</li>
 * </ol>
 *
 * <p>Transfer feed: the POLLEN does not enter the flywheels from rest. The transfer wheel
 * hands it over already moving at its surface speed {@code vIn}
 * (see {@link #getTransferSurfaceVelocity()}), so the flywheels only have to add the
 * difference {@code vShooter - vIn}. The efficiency factor applies to that added speed only:
 * <pre>vFlywheel = vIn + (vShooter - vIn) / efficiency</pre>
 * With {@code TRANSFER_RPM = 0} this reduces to the old from-rest model
 * ({@code vShooter / efficiency}).
 *
 * <p>All lengths are inches, times are seconds, angles are degrees unless noted.
 * Field coordinates: 144" x 144" field, origin (0, 0) at the bottom-left corner.
 *
 * <p>Every method returns {@code 0.0} when no valid shot exists (dead zone or bad inputs),
 * so the result is always safe to pass to {@code DcMotorEx.setVelocity()}.
 */
@Configurable
public final class ShooterCalculator {

    private static final String TAG = "ShooterCalculator";

    // ---------------------------------------------------------------- Field / targets

    /** Field side length (inches). Origin (0, 0) is the bottom-left corner. */
    public static final double FIELD_SIZE_IN = 144.0;

    /** Red HIVE center, field X (inches). */
    public static final double RED_HIVE_X_IN = 72.0;
    /** Red HIVE center, field Y (inches). */
    public static final double RED_HIVE_Y_IN = 59.25;

    /** Blue HIVE center, field X (inches). */
    public static final double BLUE_HIVE_X_IN = 72.0;
    /** Blue HIVE center, field Y (inches). */
    public static final double BLUE_HIVE_Y_IN = 84.75;

    /** Height of the HIVE target center above the floor (inches). Same for both alliances. */
    public static final double HIVE_TARGET_HEIGHT_IN = 59.55;

    // ---------------------------------------------------------------- Shooter geometry

    /** Height above the floor where the POLLEN leaves the flywheel (inches). */
    public static final double SHOOTER_EXIT_HEIGHT_IN = 11;

    /** Vertical gap S between the flywheel exit and the deflector plate (inches). */
    public static final double DEFLECTOR_GAP_IN = 4;

    /** Height above the floor where the POLLEN leaves the deflector plate (15.44488189 in). */
    public static final double RELEASE_HEIGHT_IN = SHOOTER_EXIT_HEIGHT_IN + DEFLECTOR_GAP_IN;

    /**
     * Launch angle above horizontal (degrees): the 90 degree vertical exit is deflected by
     * the 22 degree plate (measured from vertical), giving 46 degrees.
     */
    public static final double LAUNCH_ANGLE_DEG = 70.0;

    /** Vertical rise from the release point to the target center (44.10511811 in). */
    public static final double DELTA_Z_IN = HIVE_TARGET_HEIGHT_IN - RELEASE_HEIGHT_IN;

    // ---------------------------------------------------------------- Physics

    /** Gravitational acceleration (in/s^2). */
    public static final double GRAVITY_IN_PER_S2 = 386.09;

    // ---------------------------------------------------------------- Transfer feed (tunable)

    /** Transfer wheel speed (RPM) as the POLLEN is fed into the flywheels. 0 = enters from rest. */
    @Sorter(sort = 0) public static double TRANSFER_RPM = 0;

    /**
     * Transfer roller/wheel diameter (inches). This should match the physical transfer
     * roller/wheel diameter in inches.
     */
    @Sorter(sort = 1) public static double TRANSFER_WHEEL_DIAMETER_INCHES = 2.834645669;

    private static final double LAUNCH_ANGLE_RAD = Math.toRadians(LAUNCH_ANGLE_DEG);
    private static final double TAN_LAUNCH = Math.tan(LAUNCH_ANGLE_RAD);
    private static final double COS_LAUNCH = Math.cos(LAUNCH_ANGLE_RAD);

    /**
     * Dead-zone radius (about 42.6 in). At or inside this horizontal distance the straight
     * 46 degree launch line is already at or below the target ({@code d * tan(46) <= deltaZ}),
     * so no launch speed can reach it.
     */
    public static final double MIN_SHOT_DISTANCE_IN = DELTA_Z_IN / TAN_LAUNCH;

    /** Minimum time between repeated warnings, so a loop() caller does not flood the log. */
    private static final long WARN_INTERVAL_MS = 1000;
    private static long lastWarnMs = 0;

    private ShooterCalculator() {
        // Static utility class.
    }

    // ---------------------------------------------------------------- Distance

    /**
     * Horizontal distance from the robot to the center of its alliance's HIVE.
     *
     * @param robotX        robot field X (inches)
     * @param robotY        robot field Y (inches)
     * @param isRedAlliance true to target the Red HIVE, false for the Blue HIVE
     * @return distance in inches
     */
    public static double getDistanceToHive(double robotX, double robotY, boolean isRedAlliance) {
        double targetX = isRedAlliance ? RED_HIVE_X_IN : BLUE_HIVE_X_IN;
        double targetY = isRedAlliance ? RED_HIVE_Y_IN : BLUE_HIVE_Y_IN;
        return Math.hypot(robotX - targetX, robotY - targetY);
    }

    /**
     * True if a shot from this horizontal distance is physically possible with the fixed
     * launch angle, i.e. the robot is outside the dead zone.
     *
     * @param distance horizontal distance to the HIVE center (inches)
     */
    public static boolean isShotPossible(double distance) {
        // Written as a positive test so NaN and infinite distances are rejected too.
        return distance * TAN_LAUNCH > DELTA_Z_IN && !Double.isInfinite(distance);
    }

    // ---------------------------------------------------------------- Velocity

    /**
     * Speed the POLLEN must have as it leaves the deflector plate.
     *
     * <pre>v0(d) = sqrt( g * d^2 / (2 * cos^2(theta) * (d * tan(theta) - deltaZ)) )</pre>
     *
     * @param distance horizontal distance to the HIVE center (inches)
     * @return plate exit speed in in/s, or 0.0 inside the dead zone
     */
    public static double getRequiredPlateVelocity(double distance) {
        if (!isShotPossible(distance)) {
            warn("No valid shot at d=%.2f in (dead zone is d <= %.2f in)",
                    distance, MIN_SHOT_DISTANCE_IN);
            return 0.0;
        }
        double drop = distance * TAN_LAUNCH - DELTA_Z_IN; // > 0, guaranteed by the check above
        return Math.sqrt((GRAVITY_IN_PER_S2 * distance * distance)
                / (2.0 * COS_LAUNCH * COS_LAUNCH * drop));
    }

    /**
     * Speed the POLLEN must have as it leaves the flywheel, including the speed it loses
     * climbing the deflector gap.
     *
     * <pre>vShooter(d) = sqrt( v0(d)^2 + 2 * g * S )</pre>
     *
     * @param distance horizontal distance to the HIVE center (inches)
     * @return flywheel exit speed in in/s, or 0.0 inside the dead zone
     */
    public static double getRequiredShooterVelocity(double distance) {
        double v0 = getRequiredPlateVelocity(distance);
        if (v0 <= 0.0) {
            return 0.0;
        }
        return Math.sqrt(v0 * v0 + 2.0 * GRAVITY_IN_PER_S2 * DEFLECTOR_GAP_IN);
    }

    /**
     * Linear surface speed of the transfer wheel, i.e. the speed the POLLEN already has when
     * it reaches the flywheels.
     *
     * <pre>vIn = (TRANSFER_RPM / 60) * pi * TRANSFER_WHEEL_DIAMETER_INCHES</pre>
     *
     * @return transfer surface speed in in/s, or 0.0 if the RPM or diameter is not positive
     */
    public static double getTransferSurfaceVelocity() {
        if (TRANSFER_RPM <= 0.0 || TRANSFER_WHEEL_DIAMETER_INCHES <= 0.0) {
            return 0.0;
        }
        return (TRANSFER_RPM / 60.0) * (Math.PI * TRANSFER_WHEEL_DIAMETER_INCHES);
    }

    // ---------------------------------------------------------------- Wheel setpoints

    /**
     * Target flywheel speed for a shot from the given field position.
     *
     * <pre>
     * vIn       = transfer surface speed (see {@link #getTransferSurfaceVelocity()})
     * vFlywheel = vIn + (vShooter - vIn) / efficiency
     * RPM       = vFlywheel / (pi * wheelDiameter) * 60
     * </pre>
     *
     * <p>The transfer wheel feeds the POLLEN in at {@code vIn}, so the flywheels only
     * accelerate it from {@code vIn} up to {@code vShooter}; efficiency applies to that
     * added speed only. With {@code efficiency == 1} this gives {@code vFlywheel == vShooter},
     * and with {@code TRANSFER_RPM == 0} it gives the old {@code vShooter / efficiency}.
     * If {@code vFlywheel <= 0} (the transfer alone exceeds what a short shot needs) the
     * result is 0.0 so the flywheels are never commanded backward.
     *
     * <p>The shooter has two counter-rotating flywheels gripping the POLLEN from both
     * sides, so the POLLEN leaves at the wheels' surface speed. (A single flywheel against
     * a fixed surface would need twice the RPM, because the POLLEN would roll.)
     *
     * @param robotX              robot field X (inches)
     * @param robotY              robot field Y (inches)
     * @param isRedAlliance       true to target the Red HIVE, false for the Blue HIVE
     * @param wheelDiameterInches flywheel diameter (inches), must be > 0
     * @param efficiency          fraction of wheel surface speed transferred to the POLLEN,
     *                            in (0, 1]; tune this on the field
     * @return RPM of each flywheel, or 0.0 if the shot is impossible or an input is invalid
     */
    public static double calculateRPM(double robotX, double robotY, boolean isRedAlliance,
                                      double wheelDiameterInches, double efficiency) {
        if (!(wheelDiameterInches > 0.0) || !(efficiency > 0.0)) {
            warn("Invalid shooter parameters: wheelDiameter=%.3f in, efficiency=%.3f",
                    wheelDiameterInches, efficiency);
            return 0.0;
        }
        double distance = getDistanceToHive(robotX, robotY, isRedAlliance);
        double vShooter = getRequiredShooterVelocity(distance);
        if (vShooter <= 0.0) {
            return 0.0;
        }
        double vIn = getTransferSurfaceVelocity();
        double vFlywheel = vIn + (vShooter - vIn) / efficiency;
        if (vFlywheel <= 0.0) {
            return 0.0;
        }
        return (vFlywheel * 60.0) / (Math.PI * wheelDiameterInches);
    }

    /**
     * Target encoder velocity for a shot from the given field position, ready to pass
     * straight to {@code DcMotorEx.setVelocity()}.
     *
     * @param robotX              robot field X (inches)
     * @param robotY              robot field Y (inches)
     * @param isRedAlliance       true to target the Red HIVE, false for the Blue HIVE
     * @param wheelDiameterInches flywheel diameter (inches), must be > 0
     * @param efficiency          fraction of wheel surface speed transferred to the POLLEN,
     *                            in (0, 1]
     * @param ticksPerRev         encoder ticks per <b>flywheel</b> revolution (motor ticks per
     *                            rev times any motor-to-wheel gear ratio)
     * @return encoder velocity in ticks/sec, or 0.0 if the shot is impossible or an input
     *         is invalid
     */
    public static double calculateTicksPerSec(double robotX, double robotY, boolean isRedAlliance,
                                              double wheelDiameterInches, double efficiency,
                                              double ticksPerRev) {
        double rpm = calculateRPM(robotX, robotY, isRedAlliance, wheelDiameterInches, efficiency);
        return rpmToTicksPerSec(rpm, ticksPerRev);
    }

    /**
     * Converts a rotational speed to an encoder velocity.
     *
     * @param rpm         revolutions per minute
     * @param ticksPerRev encoder ticks per revolution of the shaft the RPM refers to
     * @return ticks per second
     */
    public static double rpmToTicksPerSec(double rpm, double ticksPerRev) {
        return (rpm / 60.0) * ticksPerRev;
    }

    // ---------------------------------------------------------------- Logging

    /** Logs a warning at most once per {@link #WARN_INTERVAL_MS}. */
    private static void warn(String format, Object... args) {
        long now = System.currentTimeMillis();
        if (now - lastWarnMs < WARN_INTERVAL_MS) {
            return;
        }
        lastWarnMs = now;
        RobotLog.ww(TAG, format, args);
    }
}
