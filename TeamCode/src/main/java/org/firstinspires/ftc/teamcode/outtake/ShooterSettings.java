package org.firstinspires.ftc.teamcode.outtake;

import org.firstinspires.ftc.teamcode.RobotConstants;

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
    // that scores there. P is how hard the motors push back to that speed: the P of the hub's
    // velocity PIDF, for both wheels (I, D and F are in FLYWHEEL MOTOR TUNING, at the bottom).
    // The robot blends between spots by its distance to the hive.
    // An RPM or P of 0 means "not measured" and is ignored. If no spot has a P, the wheels use
    // LEFT_HUB_P and RIGHT_HUB_P from the bottom of this file.
    //
    // TURRET is the direction the turret pointed when the balls scored, in field degrees (the
    // "Turret angle" column of the measurement sheet). It equals the turret angle on the robot
    // plus the robot heading. The code works out the same direction from the pose; the
    // difference is the correction that TurretAngleTable applies at and near this spot. A spot
    // on the robot's own half of the field is used for that half only (Y of 72 or more = top).
    // NOT_MEASURED means no turret correction from this spot.
    // ------------------------------------------------------------------------------------------
    public static final double NOT_MEASURED = Double.NaN;
    // A and B were retuned on 2026-12-28 (with BOTTOM_SHOOT and BOTTOM_ANGLE_SHOOT below). C, D, E
    // and F are NOT retuned: each is its older measured RPM plus 40, which is about what the
    // retune added at B and BOTTOM_ANGLE_SHOOT, the retuned spots as far from the hive as these.
    // P is 173 for every shot: the hub PIDF P. NOT RETUNED for the hub PIDF yet.
    public static final double A_X = 58, A_Y = 15, A_HEADING = 90, A_RPM = 1665, A_P = 173, A_TURRET = 90;
    public static final double B_X = 34, B_Y = 14, B_HEADING = 90, B_RPM = 1684, B_P = 173, B_TURRET = 59;
    public static final double C_X = 15, C_Y = 12, C_HEADING = 90, C_RPM = 1705, C_P = 173, C_TURRET = 44.5;
    public static final double D_X = 83, D_Y = 12, D_HEADING = 90, D_RPM = 1665, D_P = 173, D_TURRET = 118;
    public static final double E_X = 128, E_Y = 15, E_HEADING = 90, E_RPM = 1815, E_P = 173, E_TURRET = 149;
    // Spares for new spots.
    public static final double F_X = 56, F_Y = 8, F_HEADING = 90, F_RPM = 1684, F_P = 173, F_TURRET = 86.2;
    public static final double G_X = 0, G_Y = 0, G_HEADING = 0, G_RPM = 0, G_P = 0, G_TURRET = NOT_MEASURED;
    public static final double H_X = 0, H_Y = 0, H_HEADING = 0, H_RPM = 0, H_P = 0, H_TURRET = NOT_MEASURED;

    // ------------------------------------------------------------------------------------------
    // TOP HALF COPIES of spots A to E (Y of 72 or more). NOT MEASURED YET: each one is the bottom
    // spot mirrored across the middle line of the field (Y = 72). The manual (TU13, section 9.6)
    // puts the HIVE Structure in the center of the 144 x 144 inch FIELD with one CELL of our HIVE
    // on each side of that line, so the top half is the mirror image of the bottom half:
    //
    //     X the same, Y = 144 - Y, HEADING = 360 - HEADING, TURRET = 360 - TURRET,
    //     RPM and P the same.
    //
    // The top half uses only these spots, so tuning one does not change the bottom half. Tune
    // them on the robot the same way as A to E and put the numbers here. If every top RPM (or
    // every top P) is 0, the top half uses the bottom spots for that value instead.
    // ------------------------------------------------------------------------------------------
    public static final double TOP_A_X = 58, TOP_A_Y = 129, TOP_A_HEADING = 270, TOP_A_RPM = 1665, TOP_A_P = 173, TOP_A_TURRET = 270;
    public static final double TOP_B_X = 34, TOP_B_Y = 130, TOP_B_HEADING = 270, TOP_B_RPM = 1684, TOP_B_P = 173, TOP_B_TURRET = 294.8;
    public static final double TOP_C_X = 15, TOP_C_Y = 132, TOP_C_HEADING = 270, TOP_C_RPM = 1705, TOP_C_P = 173, TOP_C_TURRET = 315.5;
    public static final double TOP_D_X = 83, TOP_D_Y = 132, TOP_D_HEADING = 270, TOP_D_RPM = 1665, TOP_D_P = 173, TOP_D_TURRET = 242;
    public static final double TOP_E_X = 128, TOP_E_Y = 129, TOP_E_HEADING = 270, TOP_E_RPM = 1815, TOP_E_P = 173, TOP_E_TURRET = 211;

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
    // DRIVE-TO SPOTS: where the Gamepad 1 buttons of Main TeleOp drive the robot to shoot.
    //
    // X, Y and HEADING are the place the robot drives to. RPM, P and TURRET (field degrees, like
    // the spots above) are used only at and near that spot; they are not blended with the spots
    // above. RPM 0 = use the speed and P of the spots above. TURRET NOT_MEASURED = use the
    // turret correction of the spots above.
    //
    // Gamepad 1 L1 drives to whichever is nearest: these four or any spot above with an X and Y.
    // ------------------------------------------------------------------------------------------
    // Bottom half: straight shot (Circle) and angled shot (Dpad Right).
    public static final double BOTTOM_SHOOT_X = 59, BOTTOM_SHOOT_Y = 12, BOTTOM_SHOOT_HEADING = 90, BOTTOM_SHOOT_RPM = 1665, BOTTOM_SHOOT_P = 173, BOTTOM_SHOOT_TURRET = 90;
    public static final double BOTTOM_ANGLE_SHOOT_X = 30, BOTTOM_ANGLE_SHOOT_Y = 16, BOTTOM_ANGLE_SHOOT_HEADING = 57, BOTTOM_ANGLE_SHOOT_RPM = 1665, BOTTOM_ANGLE_SHOOT_P = 173, BOTTOM_ANGLE_SHOOT_TURRET = 62;
    // Top half: opposite straight shot (Square) and angled shot (Dpad Left).
    // NOT MEASURED: RPM and P are copied from the two bottom spots above.
    // Auto2TipTurret also drives to the TOP_ANGLE_SHOOT place (its point 3), with its own RPM and P.
    public static final double OPPOSE_POSE_X = 65, OPPOSE_POSE_Y = 130, OPPOSE_POSE_HEADING = 270, OPPOSE_POSE_RPM = 1665, OPPOSE_POSE_P = 173, OPPOSE_POSE_TURRET = NOT_MEASURED;
    public static final double TOP_ANGLE_SHOOT_X = 32, TOP_ANGLE_SHOOT_Y = 128, TOP_ANGLE_SHOOT_HEADING = 304, TOP_ANGLE_SHOOT_RPM = 1665, TOP_ANGLE_SHOOT_P = 173, TOP_ANGLE_SHOOT_TURRET = NOT_MEASURED;

    // ------------------------------------------------------------------------------------------
    // FLYWHEEL MOTOR TUNING. Change only when retuning the motors.
    //
    // USE_HUB_PIDF picks what holds the flywheel speed:
    //   true  = the hub's own velocity PIDF, with the HUB_I, HUB_D and HUB_F below and the P
    //           of the spots above. HUB_P is used only by a shot with no P of its own (P = 0),
    //           and by the flywheel tuning OpMode. KS, KV and KP are not used.
    //   false = the older controller: KS and KV give the base voltage and KP (volts per RPM
    //           of error) pushes back to the speed. The P of the spots above is not used.
    //
    // HUB_F does most of the work at a steady speed and HUB_P brings the speed back after a
    // ball. With HUB_I at 0 the wheels settle a little under the target; if that is more than
    // RPM_TOLERANCE the robot never counts as "at speed", so raise HUB_F until they settle on it.
    // ------------------------------------------------------------------------------------------
    public static final boolean USE_HUB_PIDF = true;
    public static final double LEFT_HUB_P = 173, LEFT_HUB_I = 0, LEFT_HUB_D = 1, LEFT_HUB_F = 10;
    public static final double RIGHT_HUB_P = 173, RIGHT_HUB_I = 0, RIGHT_HUB_D = 1, RIGHT_HUB_F = 10;
    public static final double LEFT_KS = 1.37, LEFT_KV = 0.001849, LEFT_KP = 0.02505;
    public static final double RIGHT_KS = 2.04, RIGHT_KV = 0.001872, RIGHT_KP = 0.02505;

    private ShooterSettings() {
        // Values only.
    }
}
