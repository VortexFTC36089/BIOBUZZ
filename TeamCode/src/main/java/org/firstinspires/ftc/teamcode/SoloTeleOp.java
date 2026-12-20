package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * {@link MainTeleOp} for ONE person: a single controller drives the robot and runs the
 * mechanisms. Use it to test the robot when nobody else is there to hold the second
 * controller.
 *
 * <p>The robot code is MainTeleOp's, unchanged. This class only changes where the buttons
 * are read from, and the button names on the screen. Which button does what is in
 * {@link SoloGamepad}.
 *
 * <p>Pair the controller as gamepad 1 (Options + Cross). Gamepad 2 is ignored.
 */
@TeleOp(name = RobotConstants.OpModeNames.SOLO_TELEOP, group = RobotConstants.OpModeGroups.TELEOP)
public class SoloTeleOp extends MainTeleOp {

    private final SoloGamepad solo = new SoloGamepad();

    @Override
    protected String displayName() {
        return RobotConstants.OpModeNames.SOLO_TELEOP;
    }

    /** Fills the made-up Gamepad 1 and Gamepad 2 from the one real controller. */
    @Override
    protected void readGamepads() {
        solo.update(gamepad1);
        driverPad = solo.driver;
        operatorPad = solo.operator;
    }

    @Override
    protected void addControlsHelp(boolean flowerServo) {
        telemetry.addLine("SOLO: this ONE controller does everything."
                + " Pair it as gamepad 1 (Options+Cross). Gamepad 2 is ignored.");
        telemetry.addLine("LX/LY drive, RX turn (robot-centric)  |  Share = reset pose");
        telemetry.addLine("Dpad Up/Down = speed +/-  |  R1 hold = slow");
        telemetry.addLine("Triangle (Y) = drive to top spot (opposite pose)"
                + "  |  Circle (B) = drive to bottom shooting spot");
        telemetry.addLine("Dpad Left = drive to top angle spot  |  Dpad Right = bottom angle spot"
                + "  |  any stick cancels");
        telemetry.addLine("Cross (A) hold = intake  |  L1 hold = outtake (intake backwards)");
        telemetry.addLine("Square (X) hold or L2 hold = transfer  |  R2 hold = shoot balls");
        telemetry.addLine("OTHER JOBS: hold the TOUCHPAD down, then press:");
        telemetry.addLine("  Triangle = align chassis to the hive on/off (turn stick cancels)"
                + (flowerServo ? "  |  Cross = servo A/B  |  R2 hold = twitch flower" : ""));
        telemetry.addLine("  Circle hold = reverse transfer  |  L2 hold = open gate  |  Dpad Up = zero the turret (must point straight ahead)");
        telemetry.addLine("Turret tracks the Red HIVE from Play on (audience/scoring cell picked from the robot's Y)");
        telemetry.addLine("Outtake flywheels run the whole time after Play");
        telemetry.addLine("Check now: press the touchpad down. The next line must change to HELD."
                + " If it does not, pick another button in SoloGamepad.shiftHeld().");
    }

    /**
     * Shows which jobs the buttons do right now, and whether the controller is connected.
     * The first line is read straight from the real controller, so it also works on the
     * init screen.
     */
    @Override
    protected void addGamepadStatus() {
        telemetry.addData("Touchpad", SoloGamepad.shiftHeld(gamepad1)
                ? "HELD: buttons do their OTHER jobs"
                : "not held: buttons do their normal jobs");
        telemetry.addData("Solo controller", gamepad1.getGamepadId() == Gamepad.ID_UNASSOCIATED
                ? "NOT CONNECTED (press Options+Cross on it)" : "connected as gamepad 1");
    }

    @Override
    protected String alignButtonName() {
        return "touchpad + Triangle";
    }
}
