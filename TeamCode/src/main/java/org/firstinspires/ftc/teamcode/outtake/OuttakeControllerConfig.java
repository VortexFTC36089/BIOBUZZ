package org.firstinspires.ftc.teamcode.outtake;

import com.bylazar.configurables.annotations.Configurable;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.tuning.OuttakeTuning;

/**
 * Live tuning values for {@link OuttakeSubsystem}, exposed through the
 * project's ByLazar configurable panels.
 *
 * <p>The starting values come from {@link ShooterSettings}: change them there.
 * The flywheel speed is held by the hub's velocity PIDF; each wheel can be tuned
 * independently in {@link OuttakeTuning}.
 */
@Configurable
public final class OuttakeControllerConfig {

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

    /**
     * Exponential velocity-filter weight in (0, 1]. 1.0 disables filtering;
     * lower values smooth the measured RPM (used for "at speed") at the cost of lag.
     */
    public static double VELOCITY_FILTER_ALPHA = .5;

    private OuttakeControllerConfig() {
        // Utility class.
    }
}
