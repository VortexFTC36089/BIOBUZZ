package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.outtake.OuttakeControllerConfig;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.misc.ToggleButton;

/**
 * Live gamepad tuner for the outtake flywheels. It tunes the controller that is in use
 * ({@link OuttakeControllerConfig#USE_HUB_PIDF}): the hub's velocity P, I, D and F, or
 * the custom Ks, Kv and Kp.
 *
 * <p>Gamepad 1: Cross run/stop, Triangle switch between the two controllers, L1/R1
 * select wheel, D-pad Left/Right select the gain, D-pad Up/Down adjust the selected
 * gain, Circle/Square increase/decrease its step size by a factor of ten. Each gain
 * retains its own step size. Gamepad 2 D-pad Up/Down changes the target RPM, and
 * gamepad 2 Cross switches between the primary and secondary target RPM presets.
 * Values are also exposed through the configurable panel. Nothing is saved: copy the
 * good numbers into {@code ShooterSettings}.
 *
 * <p>Hub PIDF, suggested order: with P, I and D at 0 raise F until the wheel settles
 * just under the target. Raise P until it reaches the target and recovers quickly
 * after a ball; back it off if the RPM starts to swing. Add a little D only if it
 * overshoots. Leave I at 0 unless the wheel never quite reaches the target.
 */
@TeleOp(name = "Test: Outtake PIDF / Ks Kv Kp Tuning", group = RobotConstants.OpModeGroups.TEST)
public class OuttakeTuning extends OpMode {

    private static final double[] INITIAL_GAIN_STEPS = {0.01, 0.0001, 0.0001};
    private static final double[] MIN_GAIN_STEPS = {0.0001, 0.000001, 0.000001};
    private static final double[] MAX_GAIN_STEPS = {1.0, 0.1, 0.1};
    private static final double TARGET_RPM_STEP = 100.0;
    private static final String[] GAIN_NAMES = {"Ks (V)", "Kv (V/RPM)", "Kp (V/RPM)"};

    private static final double[] HUB_INITIAL_GAIN_STEPS = {1.0, 0.1, 0.1, 0.1};
    private static final double HUB_MIN_GAIN_STEP = 0.001;
    private static final double HUB_MAX_GAIN_STEP = 100.0;
    private static final String[] HUB_GAIN_NAMES = {"P", "I", "D", "F"};

    private final ToggleButton runToggle = new ToggleButton();
    private final ToggleButton switchController = new ToggleButton();
    private final ToggleButton previousWheel = new ToggleButton();
    private final ToggleButton nextWheel = new ToggleButton();
    private final ToggleButton previousGain = new ToggleButton();
    private final ToggleButton nextGain = new ToggleButton();
    private final ToggleButton increaseGain = new ToggleButton();
    private final ToggleButton decreaseGain = new ToggleButton();
    private final ToggleButton increaseGainStep = new ToggleButton();
    private final ToggleButton decreaseGainStep = new ToggleButton();
    private final ToggleButton increaseTarget = new ToggleButton();
    private final ToggleButton decreaseTarget = new ToggleButton();
    private final ToggleButton switchTargetPreset = new ToggleButton();

    private OuttakeSubsystem outtake;
    private final double[] gainSteps = INITIAL_GAIN_STEPS.clone();
    private final double[] hubGainSteps = HUB_INITIAL_GAIN_STEPS.clone();
    private int wheelIndex;
    private int gainIndex;
    private int hubGainIndex;
    private double targetRpm;
    private boolean running;
    private boolean secondaryTargetSelected;

    @Override
    public void init() {
        outtake = new OuttakeSubsystem(hardwareMap);
        targetRpm = RobotConstants.Outtake.TARGET_RPM;
        outtake.stop();

        telemetry.setMsTransmissionInterval(50);
        telemetry.addLine("Outtake tuner ready: "
                + (OuttakeControllerConfig.USE_HUB_PIDF ? "hub PIDF" : "custom Ks/Kv/Kp"));
        telemetry.addLine("G1 Cross run/stop | Triangle hub PIDF <-> Ks/Kv/Kp");
        telemetry.addLine("G1 L1/R1 wheel | D-pad L/R gain | D-pad U/D adjust | Circle/Square step");
        telemetry.addLine("G2 D-pad U/D target RPM +/-");
        telemetry.addLine("Start with low target RPM and increase output conservatively.");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (previousWheel.update(gamepad1.left_bumper)) {
            wheelIndex = 0;
        }
        if (nextWheel.update(gamepad1.right_bumper)) {
            wheelIndex = 1;
        }
        if (switchController.update(gamepad1.triangle)) {
            OuttakeControllerConfig.USE_HUB_PIDF = !OuttakeControllerConfig.USE_HUB_PIDF;
        }
        // Read once: Panels can change it too.
        boolean hub = OuttakeControllerConfig.USE_HUB_PIDF;
        int gainCount = hub ? HUB_GAIN_NAMES.length : GAIN_NAMES.length;
        int selected = hub ? hubGainIndex : gainIndex;
        if (previousGain.update(gamepad1.dpad_left)) {
            selected = (selected + gainCount - 1) % gainCount;
        }
        if (nextGain.update(gamepad1.dpad_right)) {
            selected = (selected + 1) % gainCount;
        }
        if (hub) {
            hubGainIndex = selected;
        } else {
            gainIndex = selected;
        }

        double[] steps = hub ? hubGainSteps : gainSteps;
        if (increaseGain.update(gamepad1.dpad_up)) {
            adjustSelectedGain(hub, steps[selected]);
        }
        if (decreaseGain.update(gamepad1.dpad_down)) {
            adjustSelectedGain(hub, -steps[selected]);
        }
        if (increaseGainStep.update(gamepad1.circle)) {
            steps[selected] = Math.min(
                    hub ? HUB_MAX_GAIN_STEP : MAX_GAIN_STEPS[selected], steps[selected] * 10.0);
        }
        if (decreaseGainStep.update(gamepad1.square)) {
            steps[selected] = Math.max(
                    hub ? HUB_MIN_GAIN_STEP : MIN_GAIN_STEPS[selected], steps[selected] / 10.0);
        }
        if (increaseTarget.update(gamepad2.dpad_up)) {
            targetRpm += TARGET_RPM_STEP;
        }
        if (decreaseTarget.update(gamepad2.dpad_down)) {
            targetRpm = Math.max(0.0, targetRpm - TARGET_RPM_STEP);
        }
        if (switchTargetPreset.update(gamepad2.cross)) {
            secondaryTargetSelected = !secondaryTargetSelected;
            targetRpm = secondaryTargetSelected
                    ? RobotConstants.Outtake.SECONDARY_TARGET_RPM
                    : RobotConstants.Outtake.TARGET_RPM;
        }
        if (runToggle.update(gamepad1.cross)) {
            running = !running;
        }

        if (running) {
            outtake.setTargetRpm(targetRpm);
        } else {
            outtake.stopMotor();
        }
        outtake.update();
        // This tuner does not run the transfer, so no measured transfer RPM here.

        telemetry.addData("Tuner", running ? "RUNNING" : "STOPPED");
        telemetry.addData("Controller", hub
                ? "HUB PIDF (Triangle = Ks/Kv/Kp)" : "CUSTOM Ks/Kv/Kp (Triangle = hub PIDF)");
        telemetry.addData("Selected wheel", wheelIndex == 0 ? "LEFT" : "RIGHT");
        telemetry.addData("Selected gain", hub ? HUB_GAIN_NAMES[selected] : GAIN_NAMES[selected]);
        telemetry.addData("Selected gain step", formatGainStep(hub, selected));
        telemetry.addData("Left hub P / I / D / F", "%.3f / %.3f / %.3f / %.3f",
                OuttakeControllerConfig.LEFT_HUB_P, OuttakeControllerConfig.LEFT_HUB_I,
                OuttakeControllerConfig.LEFT_HUB_D, OuttakeControllerConfig.LEFT_HUB_F);
        telemetry.addData("Right hub P / I / D / F", "%.3f / %.3f / %.3f / %.3f",
                OuttakeControllerConfig.RIGHT_HUB_P, OuttakeControllerConfig.RIGHT_HUB_I,
                OuttakeControllerConfig.RIGHT_HUB_D, OuttakeControllerConfig.RIGHT_HUB_F);
        telemetry.addData("Left Ks / Kv / Kp", "%.3f V / %.6f V/RPM / %.6f V/RPM",
                OuttakeControllerConfig.LEFT_KS_VOLTS,
                OuttakeControllerConfig.LEFT_KV_VOLTS_PER_RPM,
                OuttakeControllerConfig.LEFT_KP_VOLTS_PER_RPM);
        telemetry.addData("Right Ks / Kv / Kp", "%.3f V / %.6f V/RPM / %.6f V/RPM",
                OuttakeControllerConfig.RIGHT_KS_VOLTS,
                OuttakeControllerConfig.RIGHT_KV_VOLTS_PER_RPM,
                OuttakeControllerConfig.RIGHT_KP_VOLTS_PER_RPM);
        telemetry.addData("Target RPM", "%.0f", targetRpm);
        telemetry.addData("Target preset", secondaryTargetSelected ? "SECONDARY" : "PRIMARY");
        telemetry.addData("Measured RPM L/R", "%.0f / %.0f",
                outtake.getLeftRpm(), outtake.getRightRpm());
        telemetry.addData("Error RPM L/R", "%.0f / %.0f",
                outtake.getLeftRpmError(), outtake.getRightRpmError());
        telemetry.addData("Battery voltage", "%.2f V", outtake.getBatteryVoltage());
        if (outtake.isUsingHubPidf()) {
            telemetry.addData("Command power L/R", "set by the hub, not reported");
        } else {
            telemetry.addData("Command power L/R", "%.3f / %.3f",
                    outtake.getLeftPowerCommand(), outtake.getRightPowerCommand());
        }
        telemetry.addData("Motor state", outtake.getMotorState());
        if (!outtake.getControllerFault().isEmpty()) {
            telemetry.addData("Controller fault", outtake.getControllerFault());
        }
        telemetry.update();
    }

    private void adjustSelectedGain(boolean hub, double change) {
        if (hub) {
            setSelectedHubGain(Math.max(0.0, getSelectedHubGain() + change));
        } else {
            setSelectedGain(Math.max(0.0, getSelectedGain() + change));
        }
    }

    private String formatGainStep(boolean hub, int selected) {
        if (hub) {
            return String.format("%.3f", hubGainSteps[selected]);
        }
        return selected == 0
                ? String.format("%.4f V", gainSteps[selected])
                : String.format("%.6f V/RPM", gainSteps[selected]);
    }

    private double getSelectedHubGain() {
        if (wheelIndex == 0) {
            switch (hubGainIndex) {
                case 0:
                    return OuttakeControllerConfig.LEFT_HUB_P;
                case 1:
                    return OuttakeControllerConfig.LEFT_HUB_I;
                case 2:
                    return OuttakeControllerConfig.LEFT_HUB_D;
                default:
                    return OuttakeControllerConfig.LEFT_HUB_F;
            }
        }
        switch (hubGainIndex) {
            case 0:
                return OuttakeControllerConfig.RIGHT_HUB_P;
            case 1:
                return OuttakeControllerConfig.RIGHT_HUB_I;
            case 2:
                return OuttakeControllerConfig.RIGHT_HUB_D;
            default:
                return OuttakeControllerConfig.RIGHT_HUB_F;
        }
    }

    private void setSelectedHubGain(double value) {
        if (wheelIndex == 0) {
            switch (hubGainIndex) {
                case 0:
                    OuttakeControllerConfig.LEFT_HUB_P = value;
                    break;
                case 1:
                    OuttakeControllerConfig.LEFT_HUB_I = value;
                    break;
                case 2:
                    OuttakeControllerConfig.LEFT_HUB_D = value;
                    break;
                default:
                    OuttakeControllerConfig.LEFT_HUB_F = value;
                    break;
            }
        } else {
            switch (hubGainIndex) {
                case 0:
                    OuttakeControllerConfig.RIGHT_HUB_P = value;
                    break;
                case 1:
                    OuttakeControllerConfig.RIGHT_HUB_I = value;
                    break;
                case 2:
                    OuttakeControllerConfig.RIGHT_HUB_D = value;
                    break;
                default:
                    OuttakeControllerConfig.RIGHT_HUB_F = value;
                    break;
            }
        }
    }

    private double getSelectedGain() {
        if (wheelIndex == 0) {
            switch (gainIndex) {
                case 0:
                    return OuttakeControllerConfig.LEFT_KS_VOLTS;
                case 1:
                    return OuttakeControllerConfig.LEFT_KV_VOLTS_PER_RPM;
                default:
                    return OuttakeControllerConfig.LEFT_KP_VOLTS_PER_RPM;
            }
        }
        switch (gainIndex) {
            case 0:
                return OuttakeControllerConfig.RIGHT_KS_VOLTS;
            case 1:
                return OuttakeControllerConfig.RIGHT_KV_VOLTS_PER_RPM;
            default:
                return OuttakeControllerConfig.RIGHT_KP_VOLTS_PER_RPM;
        }
    }

    private void setSelectedGain(double value) {
        if (wheelIndex == 0) {
            switch (gainIndex) {
                case 0:
                    OuttakeControllerConfig.LEFT_KS_VOLTS = value;
                    break;
                case 1:
                    OuttakeControllerConfig.LEFT_KV_VOLTS_PER_RPM = value;
                    break;
                default:
                    OuttakeControllerConfig.LEFT_KP_VOLTS_PER_RPM = value;
                    break;
            }
        } else {
            switch (gainIndex) {
                case 0:
                    OuttakeControllerConfig.RIGHT_KS_VOLTS = value;
                    break;
                case 1:
                    OuttakeControllerConfig.RIGHT_KV_VOLTS_PER_RPM = value;
                    break;
                default:
                    OuttakeControllerConfig.RIGHT_KP_VOLTS_PER_RPM = value;
                    break;
            }
        }
    }

    @Override
    public void stop() {
        running = false;
        if (outtake != null) {
            outtake.stop();
        }
    }
}
