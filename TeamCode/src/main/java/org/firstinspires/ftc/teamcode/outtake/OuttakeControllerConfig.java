package org.firstinspires.ftc.teamcode.outtake;

import com.bylazar.configurables.annotations.Configurable;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.tuning.OuttakeTuning;

/**
 * Live tuning values for {@link OuttakeSubsystem}, exposed through the
 * project's ByLazar configurable panels.
 *
 * <p>The starting values come from {@link ShooterSettings}: change them there.
 * {@link #USE_HUB_PIDF} picks the controller: the hub's velocity PIDF (the
 * {@code HUB} gains) or the custom one (Ks, Kv and Kp). With the custom
 * controller, a wheel whose gains are still zero receives zero voltage, while
 * the other wheel can be tuned independently in {@link OuttakeTuning}.
 */
@Configurable
public final class OuttakeControllerConfig {

    /**
     * True holds the flywheel speed with the hub's own velocity PIDF (the HUB gains).
     * False uses the custom Ks + Kv + Kp controller. It can be switched while running.
     */
    public static boolean USE_HUB_PIDF = ShooterSettings.USE_HUB_PIDF;

    /**
     * Hub velocity PIDF of the left wheel ({@code setVelocityPIDFCoefficients}). A shot
     * with its own P uses that instead of {@code LEFT_HUB_P} and {@code RIGHT_HUB_P}.
     */
    public static double LEFT_HUB_P = ShooterSettings.LEFT_HUB_P;
    public static double LEFT_HUB_I = ShooterSettings.LEFT_HUB_I;
    public static double LEFT_HUB_D = ShooterSettings.LEFT_HUB_D;
    public static double LEFT_HUB_F = ShooterSettings.LEFT_HUB_F;

    /** Hub velocity PIDF of the right wheel ({@code setVelocityPIDFCoefficients}). */
    public static double RIGHT_HUB_P = ShooterSettings.RIGHT_HUB_P;
    public static double RIGHT_HUB_I = ShooterSettings.RIGHT_HUB_I;
    public static double RIGHT_HUB_D = ShooterSettings.RIGHT_HUB_D;
    public static double RIGHT_HUB_F = ShooterSettings.RIGHT_HUB_F;

    /** Static feedforward voltage, in volts. */
    public static double LEFT_KS_VOLTS = ShooterSettings.LEFT_KS;
    /** Feedforward voltage per RPM. */
    public static double LEFT_KV_VOLTS_PER_RPM = ShooterSettings.LEFT_KV;
    /** Feedback voltage per RPM of velocity error. The P of a shot does not replace it. */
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
    public static double VELOCITY_FILTER_ALPHA = .5;

    private OuttakeControllerConfig() {
        // Utility class.
    }
}
