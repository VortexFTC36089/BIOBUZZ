package org.firstinspires.ftc.teamcode;

/**
 * Every RPM and P value for shooting, in one place. Edit a number here, then install the app.
 *
 * <p>{@link ShooterRPMTable}, {@link OuttakeControllerConfig} and {@link RobotConstants} start
 * from these values. Panels still edits them live under those three names, but Panels edits are
 * lost when the Robot Controller app restarts: copy the good ones back here.
 */
public final class ShooterSettings {

    // ------------------------------------------------------------------------------------------
    // MEASURED SPOTS. This is the part you will normally change.
    //
    // X, Y and HEADING are what the Driver Station shows at the spot. RPM is the flywheel speed
    // that scores there. P is how hard the motors push back to that speed (volts per RPM of
    // error, both wheels). The robot blends between spots by its distance to the hive.
    // An RPM or P of 0 means "not measured" and is ignored.
    //
    // TURRET is the direction the turret pointed when the balls scored, in field degrees (the
    // "Turret angle" column of the measurement sheet). It equals the turret angle on the robot
    // plus the robot heading. The code works out the same direction from the pose; the
    // difference is the correction that TurretAngleTable applies at and near this spot. A spot
    // on the robot's own half of the field is used for that half only (Y of 72 or more = top).
    // NOT_MEASURED means no turret correction from this spot.
    // ------------------------------------------------------------------------------------------
    public static final double NOT_MEASURED = Double.NaN;
    public static final double A_X = 58, A_Y = 15, A_HEADING = 90, A_RPM = 1645, A_P = 0.0245, A_TURRET = 90;
    public static final double B_X = 34, B_Y = 14, B_HEADING = 90, B_RPM = 1635, B_P = 0.0245, B_TURRET = 52.6;
    public static final double C_X = 15, C_Y = 12, C_HEADING = 90, C_RPM = 1650, C_P = 0.0245, C_TURRET = 48;
    public static final double D_X = 83, D_Y = 12, D_HEADING = 90, D_RPM = 1635, D_P = 0.0245, D_TURRET = 118;
    public static final double E_X = 128, E_Y = 15, E_HEADING = 90, E_RPM = 1750, E_P = 0.0245, E_TURRET = 150;
    // Spares for new spots.
    public static final double F_X = 0, F_Y = 0, F_HEADING = 0, F_RPM = 0, F_P = 0, F_TURRET = NOT_MEASURED;
    public static final double G_X = 0, G_Y = 0, G_HEADING = 0, G_RPM = 0, G_P = 0, G_TURRET = NOT_MEASURED;
    public static final double H_X = 0, H_Y = 0, H_HEADING = 0, H_RPM = 0, H_P = 0, H_TURRET = NOT_MEASURED;

    // ------------------------------------------------------------------------------------------
    // LIMITS AND BACKUP
    // ------------------------------------------------------------------------------------------
    /** The spots above never ask for less or more than this. */
    public static final double MIN_RPM = 1635, MAX_RPM = 3000;
    /** Used only if the spots cannot give a speed. */
    public static final double BACKUP_RPM = 1850;
    /** Second speed in the flywheel tuning OpMode. */
    public static final double SECOND_TUNING_RPM = 1300;
    /**
     * A wheel is "at speed" when this close to the target. Do not go below about 45: the speed
     * reading moves in steps of about 43 RPM.
     */
    public static final double RPM_TOLERANCE = 50;

    // ------------------------------------------------------------------------------------------
    // OPTIONAL: one fixed speed for a drive-to-spot button (Gamepad 1). RPM 0 = use the spots
    // above, which is the normal setting.
    // ------------------------------------------------------------------------------------------
    public static final double SQUARE_RPM = 0, SQUARE_P = 0.02;
    public static final double CIRCLE_RPM = 0, CIRCLE_P = 0.02;
    public static final double DPAD_LEFT_RPM = 0, DPAD_LEFT_P = 0.02;
    public static final double DPAD_RIGHT_RPM = 0, DPAD_RIGHT_P = 0.02;

    // ------------------------------------------------------------------------------------------
    // FLYWHEEL MOTOR TUNING. Change only when retuning the motors. KS and KV give the base
    // voltage. KP is used only if the spots above have no P.
    // ------------------------------------------------------------------------------------------
    public static final double LEFT_KS = 1.37, LEFT_KV = 0.001849, LEFT_KP = 0.02;
    public static final double RIGHT_KS = 2.04, RIGHT_KV = 0.001872, RIGHT_KP = 0.02;

    private ShooterSettings() {
        // Values only.
    }
}
