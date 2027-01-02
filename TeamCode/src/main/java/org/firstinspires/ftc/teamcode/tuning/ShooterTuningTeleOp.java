package org.firstinspires.ftc.teamcode.tuning;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.teamcode.MainTeleOp;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.outtake.OuttakeControllerConfig;
import org.firstinspires.ftc.teamcode.outtake.ShooterRPMTable;
import org.firstinspires.ftc.teamcode.outtake.ShooterSettings;

/**
 * {@link MainTeleOp} for tuning the shooter table ({@link ShooterRPMTable}): every tuned
 * point has a button that drives the robot to that point's X, Y and heading with Pedro
 * Pathing. Park on a point, shoot, and tune the RPM and Kp.
 *
 * <p>Everything else is Main TeleOp's: the same drivetrain, turret, flywheels and
 * telemetry. Once you pick a point, the flywheels run at THAT point's RPM and Kp
 * ({@code POINTn_RPM} and {@code POINTn_KP} in {@link ShooterRPMTable}). They are read every
 * loop, so an edit in Panels changes the flywheels at once. A point with RPM 0 means 0: the
 * flywheels stop. A Kp of 0 uses the controller's own Kp ({@link OuttakeControllerConfig}).
 * Before you pick a point the flywheels follow the table as usual.
 *
 * <p>To tune a point: drive to it, shoot, and edit its {@code POINTn_X}, {@code Y},
 * {@code HEADING_DEG}, {@code RPM} and {@code KP} in Panels (ShooterRPMTable). When it is
 * right, copy the numbers into {@link ShooterSettings}: Panels edits are lost on a restart.
 *
 * <p>ONE controller (gamepad 1). Point buttons, read live from the table, so a point edited
 * in Panels is driven to at its new position:
 * <ul>
 *   <li>Cross = point 1, Circle = 2, Square = 3, Triangle = 4,
 *       Dpad Up = 5, Dpad Right = 6, Dpad Down = 7, Dpad Left = 8</li>
 *   <li>Hold L1 with Cross = point 9, Circle = 10, Square = 11, Triangle = 12,
 *       Dpad Up = 13</li>
 * </ul>
 * A point whose X and Y are both 0 is not set and is not driven to. Any stick cancels the
 * drive.
 *
 * <p>Other buttons: sticks drive, Share relocalizes from the Limelight (or resets the pose on a
 * robot without one), R1 hold = intake,
 * R2 hold = shoot balls, L2 hold = open the gate.
 */
@TeleOp(name = RobotConstants.OpModeNames.SHOOTER_TUNING_TELEOP,
        group = RobotConstants.OpModeGroups.TEST)
public class ShooterTuningTeleOp extends MainTeleOp {

    /** Points on the table, ShooterRPMTable POINT1 to POINT13. */
    private static final int POINT_COUNT = 13;
    /** Buttons that pick a point: Cross, Circle, Square, Triangle, then Dpad Up, Right, Down, Left. */
    private static final int BUTTON_COUNT = 8;
    /** With L1 held, the first this many buttons pick points 9 to 13. */
    private static final int SECOND_PAGE_BUTTONS = 5;
    private static final int SECOND_PAGE_FIRST_POINT = 9;

    private final Gamepad driver = new Gamepad();
    private final Gamepad operator = new Gamepad();
    private final boolean[] wasDown = new boolean[BUTTON_COUNT];

    /** The point last picked, 1 to {@link #POINT_COUNT}; 0 = none yet. */
    private int selectedPoint;

    /** The picked point's RPM and Kp, read live so a Panels edit applies right away. */
    @Override
    protected double[] flywheelOverride() {
        if (selectedPoint == 0) {
            return null;
        }
        // A point's RPM of 0 means 0: the flywheels stop, they do not fall back to the table.
        double[] p = point(selectedPoint);
        return new double[]{p[3], p[4]};
    }

    @Override
    protected String displayName() {
        return RobotConstants.OpModeNames.SHOOTER_TUNING_TELEOP;
    }

    /**
     * Fills the made-up gamepads Main TeleOp reads from the one real controller, and starts
     * a drive when a point button is pressed. Buttons Main TeleOp would use for its own
     * drive-to-spot jobs are not passed on.
     */
    @Override
    protected void readGamepads() {
        Gamepad pad = gamepad1;
        driver.left_stick_x = pad.left_stick_x;
        driver.left_stick_y = pad.left_stick_y;
        driver.right_stick_x = pad.right_stick_x;
        driver.share = pad.share;
        operator.cross = pad.right_bumper;
        operator.right_bumper = pad.right_trigger > RobotConstants.Intake.TRIGGER_DEADZONE;
        operator.left_trigger = pad.left_trigger;
        driverPad = driver;
        operatorPad = operator;

        boolean[] down = {pad.cross, pad.circle, pad.square, pad.triangle,
                pad.dpad_up, pad.dpad_right, pad.dpad_down, pad.dpad_left};
        boolean secondPage = pad.left_bumper;
        // Options + Cross or Circle pairs the controller: that press must not drive.
        boolean pairing = pad.options;
        for (int i = 0; i < BUTTON_COUNT; i++) {
            if (down[i] && !wasDown[i] && !pairing) {
                int point = secondPage
                        ? (i < SECOND_PAGE_BUTTONS ? SECOND_PAGE_FIRST_POINT + i : 0)
                        : i + 1;
                if (point != 0) {
                    selectPoint(point);
                }
            }
            wasDown[i] = down[i];
        }
    }

    private void selectPoint(int number) {
        selectedPoint = number;
        double[] p = point(number);
        if (!isSet(p)) {
            return;
        }
        driveToPose(new Pose(p[0], p[1], Math.toRadians(p[2])));
    }

    /** A point with no X and Y yet (both 0) or a NaN value cannot be driven to. */
    private static boolean isSet(double[] p) {
        if (Double.isNaN(p[0]) || Double.isNaN(p[1]) || Double.isNaN(p[2])) {
            return false;
        }
        return !(p[0] == 0.0 && p[1] == 0.0);
    }

    /** @return {X, Y, heading in degrees, RPM, Kp} of a table point, as the table has it now */
    private static double[] point(int n) {
        switch (n) {
            case 1: return new double[]{ShooterRPMTable.POINT1_X, ShooterRPMTable.POINT1_Y,
                    ShooterRPMTable.POINT1_HEADING_DEG, ShooterRPMTable.POINT1_RPM,
                    ShooterRPMTable.POINT1_KP};
            case 2: return new double[]{ShooterRPMTable.POINT2_X, ShooterRPMTable.POINT2_Y,
                    ShooterRPMTable.POINT2_HEADING_DEG, ShooterRPMTable.POINT2_RPM,
                    ShooterRPMTable.POINT2_KP};
            case 3: return new double[]{ShooterRPMTable.POINT3_X, ShooterRPMTable.POINT3_Y,
                    ShooterRPMTable.POINT3_HEADING_DEG, ShooterRPMTable.POINT3_RPM,
                    ShooterRPMTable.POINT3_KP};
            case 4: return new double[]{ShooterRPMTable.POINT4_X, ShooterRPMTable.POINT4_Y,
                    ShooterRPMTable.POINT4_HEADING_DEG, ShooterRPMTable.POINT4_RPM,
                    ShooterRPMTable.POINT4_KP};
            case 5: return new double[]{ShooterRPMTable.POINT5_X, ShooterRPMTable.POINT5_Y,
                    ShooterRPMTable.POINT5_HEADING_DEG, ShooterRPMTable.POINT5_RPM,
                    ShooterRPMTable.POINT5_KP};
            case 6: return new double[]{ShooterRPMTable.POINT6_X, ShooterRPMTable.POINT6_Y,
                    ShooterRPMTable.POINT6_HEADING_DEG, ShooterRPMTable.POINT6_RPM,
                    ShooterRPMTable.POINT6_KP};
            case 7: return new double[]{ShooterRPMTable.POINT7_X, ShooterRPMTable.POINT7_Y,
                    ShooterRPMTable.POINT7_HEADING_DEG, ShooterRPMTable.POINT7_RPM,
                    ShooterRPMTable.POINT7_KP};
            case 8: return new double[]{ShooterRPMTable.POINT8_X, ShooterRPMTable.POINT8_Y,
                    ShooterRPMTable.POINT8_HEADING_DEG, ShooterRPMTable.POINT8_RPM,
                    ShooterRPMTable.POINT8_KP};
            case 9: return new double[]{ShooterRPMTable.POINT9_X, ShooterRPMTable.POINT9_Y,
                    ShooterRPMTable.POINT9_HEADING_DEG, ShooterRPMTable.POINT9_RPM,
                    ShooterRPMTable.POINT9_KP};
            case 10: return new double[]{ShooterRPMTable.POINT10_X, ShooterRPMTable.POINT10_Y,
                    ShooterRPMTable.POINT10_HEADING_DEG, ShooterRPMTable.POINT10_RPM,
                    ShooterRPMTable.POINT10_KP};
            case 11: return new double[]{ShooterRPMTable.POINT11_X, ShooterRPMTable.POINT11_Y,
                    ShooterRPMTable.POINT11_HEADING_DEG, ShooterRPMTable.POINT11_RPM,
                    ShooterRPMTable.POINT11_KP};
            case 12: return new double[]{ShooterRPMTable.POINT12_X, ShooterRPMTable.POINT12_Y,
                    ShooterRPMTable.POINT12_HEADING_DEG, ShooterRPMTable.POINT12_RPM,
                    ShooterRPMTable.POINT12_KP};
            default: return new double[]{ShooterRPMTable.POINT13_X, ShooterRPMTable.POINT13_Y,
                    ShooterRPMTable.POINT13_HEADING_DEG, ShooterRPMTable.POINT13_RPM,
                    ShooterRPMTable.POINT13_KP};
        }
    }

    @Override
    protected void addControlsHelp(boolean flowerServo, boolean turretPresent) {
        telemetry.addLine("TUNING: Shooter table. One controller (gamepad 1). After you pick a point"
                + " the flywheels use that point's RPM and Kp (edit POINTn_ in Panels, ShooterRPMTable).");
        telemetry.addLine("Drive to a table point: Cross = 1, Circle = 2, Square = 3, Triangle = 4,"
                + " Dpad Up = 5, Right = 6, Down = 7, Left = 8");
        telemetry.addLine("Hold L1 + Cross = 9, Circle = 10, Square = 11, Triangle = 12,"
                + " Dpad Up = 13  |  any stick cancels");
        telemetry.addLine("LX/LY drive, RX turn"
                + "  |  Share = X and Y from the hive AprilTags (reset pose without a Limelight)");
        telemetry.addLine("R1 hold = intake  |  R2 hold = shoot balls  |  L2 hold = open gate");
        telemetry.addLine("Outtake flywheels run the whole time after Play");
    }

    /** First lines of the driving screen: the point last picked, from the table as it is now. */
    @Override
    protected void addTopTelemetry() {
        if (selectedPoint == 0) {
            telemetry.addData("POINT", "none picked yet");
        } else {
            double[] p = point(selectedPoint);
            telemetry.addData("POINT", "%d of %d: %s%s", selectedPoint, POINT_COUNT,
                    pointName(selectedPoint), isSet(p) ? "" : " (NOT SET, no drive)");
            telemetry.addData("Point X / Y / heading", "%.1f / %.1f / %.1f deg", p[0], p[1], p[2]);
            telemetry.addData("Point RPM / Kp", "%.0f / %.5f (live from Panels)", p[3], p[4]);
            telemetry.addData("Flywheels using",
                    "POINT " + selectedPoint + " (" + pointName(selectedPoint) + ") values");
        }
        // What the robot is really doing right now, read from the subsystems.
        telemetry.addData("ACTIVE target RPM / Kp", "%.0f / L %.5f R %.5f",
                outtake.getTargetRpm(), outtake.getLeftKp(), outtake.getRightKp());
        telemetry.addData("ACTIVE wheel RPM (L / R)", "%.0f / %.0f (atSpeed=%b)",
                outtake.getLeftRpm(), outtake.getRightRpm(), outtake.atSpeed());
        telemetry.addData("ACTIVE intake / transfer / gate", "%s / %s / %s",
                intake.getState(), intake.getTransferState(),
                outtake.isGateOpen() ? "OPEN" : "CLOSED");
    }

    /** The name of a table point: the measured spot it comes from in {@link ShooterSettings}. */
    private static String pointName(int number) {
        switch (number) {
            case 1: return "Spot A";
            case 2: return "Spot B";
            case 3: return "Spot C";
            case 4: return "Spot D";
            case 5: return "Spot E";
            case 6: return "Spot F";
            case 7: return "Spot G";
            case 8: return "Spot H";
            case 9: return "Top Spot A";
            case 10: return "Top Spot B";
            case 11: return "Top Spot C";
            case 12: return "Top Spot D";
            default: return "Top Spot E";
        }
    }

    /** Shows the controller state. */
    @Override
    protected void addGamepadStatus() {
        telemetry.addData("Controller", gamepad1.getGamepadId() == Gamepad.ID_UNASSOCIATED
                ? "NOT CONNECTED (press Options+Cross on it)" : "connected as gamepad 1");
    }

    /** Only the one controller is needed here. */
    @Override
    protected String gamepadWarning() {
        return gamepad1.getGamepadId() == Gamepad.ID_UNASSOCIATED
                ? "CONTROLLER NOT CONNECTED (Options+Cross)" : null;
    }

    /** A tuning OpMode: the tuning lines are always shown. */
    @Override
    protected boolean showTuningLines() {
        return true;
    }

    @Override
    protected String alignButtonName() {
        return "not used here";
    }
}
