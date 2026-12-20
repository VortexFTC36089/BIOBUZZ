package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * Single-flywheel shooter with a voltage-compensated {@code kS} + {@code kV} feedforward and
 * a {@code kP} velocity feedback. It does NOT use the hub's velocity PIDF: the motor runs in
 * {@code RUN_WITHOUT_ENCODER}, the encoder is only read, and the motor power is the command
 * voltage divided by the live battery voltage. So the same volts are asked for whether the
 * battery is full or low.
 *
 * <h3>Control law (every {@link #update()})</h3>
 * <pre>
 * measuredRpm = motor.getVelocity() * 60 / TICKS_PER_REV     (then optional EMA filter)
 * volts       = kS + kV * targetRpm + kP * (targetRpm - filteredRpm)
 * power       = clip(volts / batteryVoltage, 0, maxOutput)
 * </pre>
 * With a target of 0 the motor is simply off (no {@code kS} is applied), so the flywheel
 * does not creep when nobody asked for a shot.
 *
 * <h3>Targets</h3>
 * {@link #updateAutoAim(double, double)} takes the target RPM from {@link ShooterCalculator}
 * for the robot's position. {@link #setManualRPM(double)} overrides that until
 * {@link #clearManualRPM()} or {@link #stop()}.
 *
 * <h3>Faults</h3>
 * A bad tick count, battery reading, gain or computed voltage turns the motor off and puts
 * the reason in {@link #getControllerFault()}. The fault clears by itself on the first loop
 * where everything is valid again.
 *
 * <p>The gain defaults are first guesses, not tuned values. Tune {@link #KV_VOLTS_PER_RPM}
 * first (volts at steady state divided by the RPM it reached), then {@link #KS_VOLTS}, then
 * {@link #KP_VOLTS_PER_RPM}. All non-final fields are live-tunable from Panels.
 */
@Configurable
public class ShooterSubsystem {

    /** Motor name in the Robot Configuration on the Driver Station. */
    public static final String MOTOR_NAME = "shooter";

    /** Encoder ticks per motor revolution (goBILDA 5203 Yellowjacket, 1:1 = 28). */
    public static double TICKS_PER_REV = 28.0;
    /** Set true if the flywheel must spin the other way. */
    public static boolean MOTOR_REVERSED = false;

    /** Volts needed just to start the flywheel turning. */
    public static double KS_VOLTS = 0.0;
    /** Volts per RPM of target speed. */
    public static double KV_VOLTS_PER_RPM = 0.002;
    /** Volts per RPM of speed error. */
    public static double KP_VOLTS_PER_RPM = 0.002;
    /** Highest motor power, 0 to 1. */
    public static double MAX_OUTPUT = 1.0;
    /** Speed filter weight in (0, 1]. 1.0 = no filtering, smaller = smoother but slower. */
    public static double VELOCITY_FILTER_ALPHA = 1.0;
    /** {@link #isAtTargetVelocity()} allows this fraction of the target as error. */
    public static double AT_SPEED_TOLERANCE = 0.05;

    private final HardwareMap hardwareMap;
    private final DcMotorEx motor;

    private double targetRpm;
    private boolean manualOverride;
    private double manualRpm;

    private double distanceInches;
    private double currentRpm;
    private boolean haveRpmSample;
    private double batteryVoltage;
    private double commandVolts;
    private double powerCommand;
    private String controllerFault = "";

    public ShooterSubsystem(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setDirection(MOTOR_REVERSED
                ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.0);
    }

    // ---- Targeting ----

    /**
     * @return target RPM for this spot from {@link ShooterCalculator}, 0 if no valid shot
     */
    public double calculateRPM(double robotX, double robotY) {
        return ShooterCalculator.calculateRPM(robotX, robotY);
    }

    /** @return encoder ticks per second that equal {@code rpm} */
    public double rpmToTicksPerSec(double rpm) {
        return (rpm / 60.0) * TICKS_PER_REV;
    }

    /**
     * Sets the target from the robot's position, then runs {@link #update()}. A manual RPM
     * from {@link #setManualRPM(double)} wins over the calculated one. Call once per loop
     * INSTEAD of {@link #update()}.
     */
    public void updateAutoAim(double robotX, double robotY) {
        distanceInches = ShooterCalculator.getDistance(robotX, robotY);
        if (!manualOverride) {
            targetRpm = calculateRPM(robotX, robotY);
        }
        update();
    }

    /**
     * Overrides the calculated RPM, for testing or driver control. Applied on the next
     * {@link #update()} or {@link #updateAutoAim(double, double)}.
     */
    public void setManualRPM(double manualRPM) {
        manualRpm = manualRPM;
        manualOverride = true;
    }

    /** Goes back to the RPM from {@link ShooterCalculator}. */
    public void clearManualRPM() {
        manualOverride = false;
    }

    // ---- Control ----

    /**
     * Reads the speed and battery, runs the controller and writes the motor power. Call
     * once per OpMode loop.
     */
    public void update() {
        if (manualOverride) {
            targetRpm = manualRpm;
        }

        if (!isFinitePositive(TICKS_PER_REV)) {
            fault("TICKS_PER_REV must be positive");
            return;
        }
        if (!gainsAreValid()) {
            fault("kS, kV, kP, MAX_OUTPUT and filter alpha must be finite and valid");
            return;
        }
        if (!Double.isFinite(targetRpm) || targetRpm < 0.0) {
            fault("target RPM is not a valid number");
            return;
        }

        double measuredRpm = motor.getVelocity() * 60.0 / TICKS_PER_REV;
        if (!Double.isFinite(measuredRpm)) {
            fault("measured RPM is not a number");
            return;
        }
        currentRpm = haveRpmSample
                ? currentRpm + VELOCITY_FILTER_ALPHA * (measuredRpm - currentRpm)
                : measuredRpm;
        haveRpmSample = true;

        batteryVoltage = readBatteryVoltage();
        if (!isFinitePositive(batteryVoltage)) {
            fault("no valid battery voltage");
            return;
        }

        if (targetRpm <= 0.0) {
            controllerFault = "";
            commandVolts = 0.0;
            powerCommand = 0.0;
            motor.setPower(0.0);
            return;
        }

        double feedforwardVolts = KS_VOLTS + KV_VOLTS_PER_RPM * targetRpm;
        double feedbackVolts = KP_VOLTS_PER_RPM * (targetRpm - currentRpm);
        double volts = feedforwardVolts + feedbackVolts;
        if (!Double.isFinite(volts)) {
            fault("command voltage is not a number");
            return;
        }

        commandVolts = volts;
        powerCommand = clip(volts / batteryVoltage, 0.0, MAX_OUTPUT);
        motor.setPower(powerCommand);
        controllerFault = "";
    }

    /** Sets the target to 0 and turns the motor off right away. */
    public void stop() {
        targetRpm = 0.0;
        manualOverride = false;
        commandVolts = 0.0;
        powerCommand = 0.0;
        motor.setPower(0.0);
    }

    /**
     * @return true when a shot is wanted, nothing is faulted, and the filtered speed is
     *         within {@link #AT_SPEED_TOLERANCE} (5%) of the target
     */
    public boolean isAtTargetVelocity() {
        return targetRpm > 0.0
                && controllerFault.isEmpty()
                && Math.abs(targetRpm - currentRpm) <= targetRpm * AT_SPEED_TOLERANCE;
    }

    // ---- Telemetry ----

    /** @return distance to the active CELL at the last {@link #updateAutoAim}, inches */
    public double getDistance() {
        return distanceInches;
    }

    public double getTargetRPM() {
        return targetRpm;
    }

    /** @return filtered flywheel speed, RPM */
    public double getCurrentRPM() {
        return currentRpm;
    }

    /** @return target minus current RPM */
    public double getVelocityError() {
        return targetRpm - currentRpm;
    }

    /** @return voltage the controller asked for, before dividing by the battery */
    public double getCommandVoltage() {
        return commandVolts;
    }

    /** @return power sent to the motor, 0 to 1 */
    public double getPowerCommand() {
        return powerCommand;
    }

    public double getBatteryVoltage() {
        return batteryVoltage;
    }

    /** @return why the motor was turned off, or an empty string when all is well */
    public String getControllerFault() {
        return controllerFault;
    }

    // ---- Internals ----

    private void fault(String reason) {
        controllerFault = reason;
        commandVolts = 0.0;
        powerCommand = 0.0;
        motor.setPower(0.0);
    }

    private boolean gainsAreValid() {
        return isFiniteNonNegative(KS_VOLTS)
                && isFiniteNonNegative(KV_VOLTS_PER_RPM)
                && isFiniteNonNegative(KP_VOLTS_PER_RPM)
                && isFiniteNonNegative(MAX_OUTPUT) && MAX_OUTPUT <= 1.0
                && isFinitePositive(VELOCITY_FILTER_ALPHA) && VELOCITY_FILTER_ALPHA <= 1.0;
    }

    /** @return lowest valid battery reading across all voltage sensors, or 0 if none */
    private double readBatteryVoltage() {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.getAll(VoltageSensor.class)) {
            double voltage = sensor.getVoltage();
            if (isFinitePositive(voltage) && voltage < lowest) {
                lowest = voltage;
            }
        }
        return Double.isInfinite(lowest) ? 0.0 : lowest;
    }

    private static boolean isFinitePositive(double value) {
        return Double.isFinite(value) && value > 0.0;
    }

    private static boolean isFiniteNonNegative(double value) {
        return Double.isFinite(value) && value >= 0.0;
    }

    private static double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
