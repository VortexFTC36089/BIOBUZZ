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
    // P FOR EVERY SPOT. How hard the motors push back to the target speed after a ball slows
    // them down (volts per RPM of error, both wheels). It does not depend on the distance, so
    // it is one number. Tune it once with full volleys: raise it until the wheel speed starts
    // to hunt up and down, then take about a third off.
    // ------------------------------------------------------------------------------------------
    public static final double P = 0.032;

    // ------------------------------------------------------------------------------------------
    // MEASURED SPOTS. This is the part you will normally change. The OpMode
    // "Test: Shooter Point Tuner" measures a spot and shows its finished line to copy here.
    //
    // X, Y and HEADING are what the Driver Station shows at the spot. RPM is the flywheel speed
    // that scores there: the middle between the lowest and the highest RPM that score a full
    // volley. The robot blends between spots by its distance to the hive.
    // An RPM of 0 means "not measured" and is ignored. P is the one value above; give a spot
    // its own number only if it really needs one.
    //
    // TURRET is the direction the turret pointed when the balls scored, in field degrees (the
    // "Turret angle" column of the measurement sheet). It equals the turret angle on the robot
    // plus the robot heading. The code works out the same direction from the pose; the
    // difference is the correction that TurretAngleTable applies at and near this spot. A spot
    // on the robot's own half of the field is used for that half only (Y of 72 or more = top).
    // NOT_MEASURED means no turret correction from this spot.
    //
    // CHASSIS is for shooting WITHOUT the turret: the robot heading (field degrees, as on the
    // Driver Station) that scored at this spot with the turret straight ahead. The difference
    // from the heading worked out from the position is the correction that ChassisAlignTable
    // applies at and near this spot. NOT_MEASURED means no chassis correction from this spot.
    // ------------------------------------------------------------------------------------------
    public static final double NOT_MEASURED = Double.NaN;
    public static final double A_X = 57, A_Y = 13, A_HEADING = 90, A_RPM = 1776, A_P = P, A_TURRET = 90, A_CHASSIS = NOT_MEASURED;
    public static final double B_X = 34, B_Y = 14, B_HEADING = 90, B_RPM = 1775, B_P = P, B_TURRET = 65.2, B_CHASSIS = NOT_MEASURED;
    public static final double C_X = 15, C_Y = 12, C_HEADING = 90, C_RPM = 1796, C_P = P, C_TURRET = 44.5, C_CHASSIS = NOT_MEASURED;
    public static final double D_X = 83, D_Y = 12, D_HEADING = 90, D_RPM = 1756, D_P = P, D_TURRET = 118, D_CHASSIS = NOT_MEASURED;
    public static final double E_X = 128, E_Y = 15, E_HEADING = 90, E_RPM = 1806, E_P = P, E_TURRET = 149, E_CHASSIS = NOT_MEASURED;
    public static final double F_X = 56, F_Y = 8, F_HEADING = 90, F_RPM = 1775, F_P = P, F_TURRET = 86.2, F_CHASSIS = NOT_MEASURED;
    public static final double G_X = 0, G_Y = 0, G_HEADING = 0, G_RPM = 0, G_P = P, G_TURRET = NOT_MEASURED, G_CHASSIS = NOT_MEASURED;
    public static final double H_X = 0, H_Y = 0, H_HEADING = 0, H_RPM = 0, H_P = P, H_TURRET = NOT_MEASURED, H_CHASSIS = NOT_MEASURED;
    // I and J: extra spots, for places you shoot from often or where the RPM changes fast.
    public static final double I_X = 0, I_Y = 0, I_HEADING = 0, I_RPM = 0, I_P = P, I_TURRET = NOT_MEASURED, I_CHASSIS = NOT_MEASURED;
    public static final double J_X = 0, J_Y = 0, J_HEADING = 0, J_RPM = 0, J_P = P, J_TURRET = NOT_MEASURED, J_CHASSIS = NOT_MEASURED;

    // ------------------------------------------------------------------------------------------
    // TOP HALF spots (Y of 72 or more). TOP_A to TOP_E are NOT MEASURED YET: each one is the
    // bottom spot mirrored across the middle line of the field (Y = 72). The manual (TU13,
    // section 9.6) puts the HIVE Structure in the center of the 144 x 144 inch FIELD with one
    // CELL of our HIVE on each side of that line, so the top half is the mirror image of the
    // bottom half:
    //
    //     X the same, Y = 144 - Y, HEADING = 360 - HEADING, TURRET = 360 - TURRET,
    //     RPM and P the same.
    //
    // The top half uses only these spots, so tuning one does not change the bottom half. Tune
    // them on the robot the same way as A to H and put the numbers here. If every top RPM is 0,
    // the top half uses the bottom spots for it instead.
    // ------------------------------------------------------------------------------------------
    public static final double TOP_A_X = 58, TOP_A_Y = 129, TOP_A_HEADING = 270, TOP_A_RPM = 1776, TOP_A_P = P, TOP_A_TURRET = 270, TOP_A_CHASSIS = NOT_MEASURED;
    public static final double TOP_B_X = 34, TOP_B_Y = 130, TOP_B_HEADING = 270, TOP_B_RPM = 1776, TOP_B_P = P, TOP_B_TURRET = 294.8, TOP_B_CHASSIS = NOT_MEASURED;
    public static final double TOP_C_X = 15, TOP_C_Y = 132, TOP_C_HEADING = 270, TOP_C_RPM = 1781, TOP_C_P = P, TOP_C_TURRET = 315.5, TOP_C_CHASSIS = NOT_MEASURED;
    public static final double TOP_D_X = 83, TOP_D_Y = 132, TOP_D_HEADING = 270, TOP_D_RPM = 1765, TOP_D_P = P, TOP_D_TURRET = 242, TOP_D_CHASSIS = NOT_MEASURED;
    public static final double TOP_E_X = 128, TOP_E_Y = 129, TOP_E_HEADING = 270, TOP_E_RPM = 1775, TOP_E_P = P, TOP_E_TURRET = 211, TOP_E_CHASSIS = NOT_MEASURED;
    public static final double TOP_F_X = 0, TOP_F_Y = 0, TOP_F_HEADING = 0, TOP_F_RPM = 0, TOP_F_P = P, TOP_F_TURRET = NOT_MEASURED, TOP_F_CHASSIS = NOT_MEASURED;
    public static final double TOP_G_X = 0, TOP_G_Y = 0, TOP_G_HEADING = 0, TOP_G_RPM = 0, TOP_G_P = P, TOP_G_TURRET = NOT_MEASURED, TOP_G_CHASSIS = NOT_MEASURED;
    public static final double TOP_H_X = 0, TOP_H_Y = 0, TOP_H_HEADING = 0, TOP_H_RPM = 0, TOP_H_P = P, TOP_H_TURRET = NOT_MEASURED, TOP_H_CHASSIS = NOT_MEASURED;
    // TOP_I and TOP_J: extra spots for the top half.
    public static final double TOP_I_X = 0, TOP_I_Y = 0, TOP_I_HEADING = 0, TOP_I_RPM = 0, TOP_I_P = P, TOP_I_TURRET = NOT_MEASURED, TOP_I_CHASSIS = NOT_MEASURED;
    public static final double TOP_J_X = 0, TOP_J_Y = 0, TOP_J_HEADING = 0, TOP_J_RPM = 0, TOP_J_P = P, TOP_J_TURRET = NOT_MEASURED, TOP_J_CHASSIS = NOT_MEASURED;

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
    /**
     * Speed trim (volts per RPM of error, per second). It slowly corrects the voltage until
     * the wheel's average speed is exactly the target RPM. 0 switches it off.
     */
    public static final double KI = 0.02;

    private ShooterSettings() {
        // Values only.
    }
}
