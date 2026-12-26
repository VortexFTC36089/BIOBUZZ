package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Live tuning values for {@link OuttakeSubsystem}, exposed through the
 * project's ByLazar configurable panels.
 *
 * <p>The controller is Ks + Kv (base voltage for the target speed), Kp (pushes back when
 * the speed is off, mostly after a ball) and a slow speed trim (removes what is left).
 *
 * <p>The starting values come from {@link ShooterSettings}: change them there.
 * A wheel whose gains are still zero receives zero voltage, while the other
 * wheel can be tuned independently in {@link OuttakeTuning}.
 */
@Configurable
public final class OuttakeControllerConfig {

    /** Static feedforward voltage, in volts. */
    public static double LEFT_KS_VOLTS = ShooterSettings.LEFT_KS;
    /** Feedforward voltage per RPM. */
    public static double LEFT_KV_VOLTS_PER_RPM = ShooterSettings.LEFT_KV;
    /** Feedback voltage per RPM of velocity error. */
    public static double LEFT_KP_VOLTS_PER_RPM = ShooterSettings.LEFT_KP;

    /** Static feedforward voltage, in volts. */
    public static double RIGHT_KS_VOLTS = ShooterSettings.RIGHT_KS;
    /** Feedforward voltage per RPM. */
    public static double RIGHT_KV_VOLTS_PER_RPM = ShooterSettings.RIGHT_KV;
    /** Feedback voltage per RPM of velocity error. */
    public static double RIGHT_KP_VOLTS_PER_RPM = ShooterSettings.RIGHT_KP;

    /** Maximum normalized motor power in [0, 1]. */
    public static double MAX_OUTPUT = 1.0;

    /**
     * Exponential velocity-filter weight in (0, 1]. 1.0 disables filtering;
     * lower values smooth encoder noise at the cost of added feedback latency.
     */
    public static double VELOCITY_FILTER_ALPHA = 1.0;

    /**
     * Speed trim: volts added per RPM of error, per second. It slowly moves the voltage
     * until the wheel's average speed is exactly the target, on any battery and as the
     * motors warm up. Ks, Kv and Kp alone leave the wheel a few RPM off, and how far off
     * changes with Kp. 0 switches the trim off.
     *
     * <p>The trim only builds while the gate is closed and the wheel is within
     * {@link #TRIM_ZONE_RPM} of the target, so a volley does not wind it up.
     */
    public static double KI_VOLTS_PER_RPM_SECOND = ShooterSettings.KI;
    /** The trim only builds while the wheel is this close to the target (RPM). */
    public static double TRIM_ZONE_RPM = 120.0;
    /** The trim never adds or takes away more than this (volts). */
    public static double TRIM_MAX_VOLTS = 1.5;

    /**
     * How long (seconds) the "steady RPM" on the Driver Station is averaged over. The raw
     * reading moves in steps of about 43 RPM; the average shows the real speed.
     */
    public static double AVERAGE_RPM_SECONDS = 0.5;

    private OuttakeControllerConfig() {
        // Utility class.
    }
}
