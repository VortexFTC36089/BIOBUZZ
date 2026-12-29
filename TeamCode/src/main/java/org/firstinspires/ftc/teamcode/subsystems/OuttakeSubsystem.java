package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.outtake.OuttakeControllerConfig;
import org.firstinspires.ftc.teamcode.outtake.ShooterRPMTable;

/**
 * Dual-motor outtake with a manually controlled game-piece gate. The flywheel speed is
 * held by one of two controllers, picked by {@link OuttakeControllerConfig#USE_HUB_PIDF}:
 *
 * <ul>
 *   <li>{@code true}: the hub's own velocity PIDF. The motors run in
 *       {@code RUN_USING_ENCODER} with {@code setVelocity()}, using the hub P, I, D and F
 *       gains in {@link OuttakeControllerConfig}. A shot with its own P
 *       ({@link #outtakeAt(double, double)}) uses that P on both wheels instead.</li>
 *   <li>{@code false}: custom voltage feedforward (Ks + Kv) and proportional feedback
 *       (Kp), with the motors in {@code RUN_WITHOUT_ENCODER}. The P of a shot is not
 *       used: it is a hub P, in different units.</li>
 * </ul>
 *
 * <p>Call {@link #update()} once per OpMode loop. Encoder velocity is measured in
 * ticks/second and converted to RPM using {@link RobotConstants.Outtake#TICKS_PER_REV}.
 * Stopped wheels always coast in {@code RUN_WITHOUT_ENCODER} at zero power.
 */
public class OuttakeSubsystem {

    public enum MotorState {
        OFF,
        SPINNING_UP,
        AT_SPEED
    }

    private static final double MAX_HUB_GAIN = 32767.0;

    private final DcMotorEx leftMotor;
    private final DcMotorEx rightMotor;
    private final Servo gateServo;
    private final HardwareMap hardwareMap;

    private boolean gateOpen;
    private boolean gateRequestedOpen;
    private MotorState motorState = MotorState.OFF;
    private double targetRpm;
    /** Hub P of the current shot, for both wheels; 0 uses OuttakeControllerConfig. */
    private double shotKp;
    private double measuredLeftRpm;
    private double measuredRightRpm;
    private double filteredLeftRpm;
    private double filteredRightRpm;
    private boolean velocityFilterInitialized;
    private double batteryVoltage;
    private double leftPowerCommand;
    private double rightPowerCommand;
    private double leftVoltageCommand;
    private double rightVoltageCommand;
    private String controllerFault = "";
    /** Run mode last sent to both motors, so it is only sent when it changes. */
    private DcMotor.RunMode runMode;
    private boolean usingHubPidf;
    /** Hub gains last sent to each motor (P, I, D, F). NaN = nothing sent yet. */
    private final double[] sentLeftHubGains = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private final double[] sentRightHubGains = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

    public OuttakeSubsystem(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
        leftMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.Outtake.LEFT_MOTOR);
        rightMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.Outtake.RIGHT_MOTOR);

        leftMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        rightMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        leftMotor.setDirection(DcMotorEx.Direction.FORWARD);
        rightMotor.setDirection(DcMotorEx.Direction.REVERSE);
        setMotorPowers(0.0, 0.0);
        // Sent now so the first spin-up does not wait for it.
        usingHubPidf = OuttakeControllerConfig.USE_HUB_PIDF;
        if (usingHubPidf && validHubGains()) {
            sendHubGainsIfChanged();
        }

        gateServo = hardwareMap.get(Servo.class, RobotConstants.Outtake.GATE_SERVO);
        gateOpen = false;
        gateRequestedOpen = false;
        gateServo.setPosition(RobotConstants.Outtake.GATE_CLOSED_POSITION);
    }

    /**
     * Requests the gate state. The change is applied on the next {@link #update()}.
     */
    public void setGateOpen(boolean open) {
        gateRequestedOpen = open;
    }

    private void applyGate() {
        if (gateRequestedOpen == gateOpen) {
            return;
        }
        gateOpen = gateRequestedOpen;
        gateServo.setPosition(gateOpen
                ? RobotConstants.Outtake.GATE_OPEN_POSITION
                : RobotConstants.Outtake.GATE_CLOSED_POSITION);
    }

    /** Uses the dashboard-configurable default target RPM. */
    public void outtake() {
        setTargetRpm(RobotConstants.Outtake.TARGET_RPM);
    }

    /**
     * Uses the RPM and P that {@link ShooterRPMTable} gives for the robot's distance to
     * the hive.
     *
     * @param pose current robot pose from the follower
     */
    public void outtakeFrom(Pose pose) {
        outtakeAt(ShooterRPMTable.rpmFor(pose), ShooterRPMTable.kpFor(pose));
    }

    /**
     * Uses a given RPM and P.
     *
     * @param rpm target flywheel speed
     * @param kp  hub velocity PIDF P for both wheels; 0 uses the left and right hub P in
     *            {@link OuttakeControllerConfig}. Not used by the custom Ks/Kv/Kp
     *            controller ({@link OuttakeControllerConfig#USE_HUB_PIDF} false).
     */
    public void outtakeAt(double rpm, double kp) {
        setTargetRpm(rpm);
        shotKp = kp;
    }

    /**
     * Requests a non-negative flywheel speed, using the P values in
     * {@link OuttakeControllerConfig}. Negative values stop the wheels;
     * non-finite values are rejected rather than being allowed into the controller.
     */
    public void setTargetRpm(double rpm) {
        if (Double.isNaN(rpm) || Double.isInfinite(rpm)) {
            throw new IllegalArgumentException("Target RPM must be finite");
        }
        targetRpm = Math.max(0.0, rpm);
        shotKp = 0.0;
        // TeleOp calls this every loop, before the shoot command checks atSpeed(), so the
        // state has to come from the measured speed and must not just reset to SPINNING_UP.
        motorState = stateForMeasuredSpeed();
        if (targetRpm == 0.0) {
            setMotorPowers(0.0, 0.0);
        }
    }

    /** Immediately removes motor power without waiting for another OpMode loop. */
    public void stopMotor() {
        targetRpm = 0.0;
        motorState = MotorState.OFF;
        setMotorPowers(0.0, 0.0);
    }

    /** Immediately stops both flywheels and closes the gate. */
    public void stop() {
        stopMotor();
        gateRequestedOpen = false;
        applyGate();
    }

    /**
     * Samples encoders and battery voltage, then commands both wheels with the hub PIDF
     * or the custom controller. Call once per OpMode loop.
     */
    public void update() {
        applyGate();
        usingHubPidf = OuttakeControllerConfig.USE_HUB_PIDF;

        double ticksPerRev = RobotConstants.Outtake.TICKS_PER_REV;
        double alpha = OuttakeControllerConfig.VELOCITY_FILTER_ALPHA;
        if (!isFinitePositive(ticksPerRev)
                || !isFinitePositive(alpha)
                || alpha > 1.0) {
            failSafe("TICKS_PER_REV must be positive and filter alpha must be in (0, 1]");
            measuredLeftRpm = 0.0;
            measuredRightRpm = 0.0;
            return;
        }

        measuredLeftRpm = ticksPerSecToRpm(leftMotor.getVelocity(), ticksPerRev);
        measuredRightRpm = ticksPerSecToRpm(rightMotor.getVelocity(), ticksPerRev);
        if (!isFinite(measuredLeftRpm) || !isFinite(measuredRightRpm)) {
            failSafe("Encoder velocity is not finite");
            return;
        }

        if (!velocityFilterInitialized) {
            filteredLeftRpm = measuredLeftRpm;
            filteredRightRpm = measuredRightRpm;
            velocityFilterInitialized = true;
        } else {
            filteredLeftRpm = alpha * measuredLeftRpm + (1.0 - alpha) * filteredLeftRpm;
            filteredRightRpm = alpha * measuredRightRpm + (1.0 - alpha) * filteredRightRpm;
        }

        if (targetRpm <= 0.0) {
            controllerFault = "";
            motorState = MotorState.OFF;
            setMotorPowers(0.0, 0.0);
            return;
        }

        batteryVoltage = readBatteryVoltage();
        if (usingHubPidf ? !commandHubPidf(ticksPerRev) : !commandCustomController()) {
            return;
        }

        controllerFault = "";
        motorState = stateForMeasuredSpeed();

        // Record of each volley, to see how far the wheels slow down between balls.
        if (gateOpen) {
            if (usingHubPidf) {
                RobotLog.ii("SHOTLOG", "target=%.0f left=%.0f right=%.0f hubPidf battery=%.1f",
                        targetRpm, measuredLeftRpm, measuredRightRpm, batteryVoltage);
            } else {
                RobotLog.ii("SHOTLOG", "target=%.0f left=%.0f right=%.0f powerL=%.2f powerR=%.2f battery=%.1f",
                        targetRpm, measuredLeftRpm, measuredRightRpm,
                        leftPowerCommand, rightPowerCommand, batteryVoltage);
            }
        }
    }

    /**
     * Hands the target speed to the hub's velocity PIDF. The battery voltage is not
     * needed here: the hub closes the loop on the encoder by itself.
     *
     * @return false if the wheels were stopped because of a bad setting
     */
    private boolean commandHubPidf(double ticksPerRev) {
        if (!validHubGains()) {
            failSafe("Invalid hub PIDF gain");
            return false;
        }
        sendHubGainsIfChanged();
        setRunMode(DcMotor.RunMode.RUN_USING_ENCODER);
        double ticksPerSec = targetRpm * ticksPerRev / 60.0;
        leftMotor.setVelocity(ticksPerSec);
        rightMotor.setVelocity(ticksPerSec);
        // The hub picks the motor power itself and does not report it.
        leftPowerCommand = 0.0;
        rightPowerCommand = 0.0;
        leftVoltageCommand = 0.0;
        rightVoltageCommand = 0.0;
        return true;
    }

    /**
     * Custom Ks + Kv + Kp controller, in volts.
     *
     * @return false if the wheels were stopped because of a bad setting or reading
     */
    private boolean commandCustomController() {
        if (!validControllerConfiguration()) {
            failSafe("Invalid Ks/Kv/Kp or maximum-output setting");
            return false;
        }
        if (!isFinitePositive(batteryVoltage)) {
            failSafe("No valid battery voltage reading");
            return false;
        }

        double leftVolts = calculateCommandVoltage(
                OuttakeControllerConfig.LEFT_KS_VOLTS,
                OuttakeControllerConfig.LEFT_KV_VOLTS_PER_RPM,
                getLeftKp(),
                filteredLeftRpm);
        double rightVolts = calculateCommandVoltage(
                OuttakeControllerConfig.RIGHT_KS_VOLTS,
                OuttakeControllerConfig.RIGHT_KV_VOLTS_PER_RPM,
                getRightKp(),
                filteredRightRpm);
        if (!isFinite(leftVolts) || !isFinite(rightVolts)) {
            failSafe("Controller voltage calculation is not finite");
            return false;
        }

        double maxPower = OuttakeControllerConfig.MAX_OUTPUT;
        setMotorPowers(clip(leftVolts / batteryVoltage, 0.0, maxPower),
                clip(rightVolts / batteryVoltage, 0.0, maxPower));
        return true;
    }

    /** Sends a motor's hub P, I, D and F only when Panels (or the tuner) has changed one. */
    private void sendHubGainsIfChanged() {
        sendHubGainsIfChanged(leftMotor, sentLeftHubGains,
                leftHubP(), OuttakeControllerConfig.LEFT_HUB_I,
                OuttakeControllerConfig.LEFT_HUB_D, OuttakeControllerConfig.LEFT_HUB_F);
        sendHubGainsIfChanged(rightMotor, sentRightHubGains,
                rightHubP(), OuttakeControllerConfig.RIGHT_HUB_I,
                OuttakeControllerConfig.RIGHT_HUB_D, OuttakeControllerConfig.RIGHT_HUB_F);
    }

    private static void sendHubGainsIfChanged(DcMotorEx motor, double[] sent,
                                              double p, double i, double d, double f) {
        // A NaN in "sent" (nothing sent yet) is different from every number.
        if (sent[0] == p && sent[1] == i && sent[2] == d && sent[3] == f) {
            return;
        }
        motor.setVelocityPIDFCoefficients(p, i, d, f);
        sent[0] = p;
        sent[1] = i;
        sent[2] = d;
        sent[3] = f;
    }

    private boolean validHubGains() {
        return isHubGain(leftHubP())
                && isHubGain(OuttakeControllerConfig.LEFT_HUB_I)
                && isHubGain(OuttakeControllerConfig.LEFT_HUB_D)
                && isHubGain(OuttakeControllerConfig.LEFT_HUB_F)
                && isHubGain(rightHubP())
                && isHubGain(OuttakeControllerConfig.RIGHT_HUB_I)
                && isHubGain(OuttakeControllerConfig.RIGHT_HUB_D)
                && isHubGain(OuttakeControllerConfig.RIGHT_HUB_F);
    }

    /** Hub P of the left wheel: the current shot's own P if it has one. */
    private double leftHubP() {
        return shotKp > 0.0 ? shotKp : OuttakeControllerConfig.LEFT_HUB_P;
    }

    /** Hub P of the right wheel: the current shot's own P if it has one. */
    private double rightHubP() {
        return shotKp > 0.0 ? shotKp : OuttakeControllerConfig.RIGHT_HUB_P;
    }

    /** The hub stores a gain as a 32-bit number of 1/65536ths, so it must stay below 32767. */
    private static boolean isHubGain(double value) {
        return isFiniteNonNegative(value) && value < MAX_HUB_GAIN;
    }

    /** Sends a run mode to both motors only when it changes. */
    private void setRunMode(DcMotor.RunMode mode) {
        if (runMode == mode) {
            return;
        }
        leftMotor.setMode(mode);
        rightMotor.setMode(mode);
        runMode = mode;
    }

    /** State for the current target, judged from the last measured wheel speeds. */
    private MotorState stateForMeasuredSpeed() {
        if (targetRpm <= 0.0) {
            return MotorState.OFF;
        }
        double tolerance = RobotConstants.Outtake.RPM_TOLERANCE;
        boolean atSpeed = velocityFilterInitialized
                && controllerFault.isEmpty()
                && isFinite(tolerance) && tolerance >= 0.0
                && Math.abs(filteredLeftRpm - targetRpm) <= tolerance
                && Math.abs(filteredRightRpm - targetRpm) <= tolerance;
        return atSpeed ? MotorState.AT_SPEED : MotorState.SPINNING_UP;
    }

    private boolean validControllerConfiguration() {
        return isFiniteNonNegative(OuttakeControllerConfig.LEFT_KS_VOLTS)
                && isFiniteNonNegative(OuttakeControllerConfig.LEFT_KV_VOLTS_PER_RPM)
                && isFiniteNonNegative(OuttakeControllerConfig.LEFT_KP_VOLTS_PER_RPM)
                && isFiniteNonNegative(OuttakeControllerConfig.RIGHT_KS_VOLTS)
                && isFiniteNonNegative(OuttakeControllerConfig.RIGHT_KV_VOLTS_PER_RPM)
                && isFiniteNonNegative(OuttakeControllerConfig.RIGHT_KP_VOLTS_PER_RPM)
                && isFinite(OuttakeControllerConfig.MAX_OUTPUT)
                && OuttakeControllerConfig.MAX_OUTPUT >= 0.0
                && OuttakeControllerConfig.MAX_OUTPUT <= 1.0;
    }

    private double calculateCommandVoltage(double kS, double kV, double kP, double actualRpm) {
        double feedforwardVolts = kS + kV * targetRpm;
        double feedbackVolts = kP * (targetRpm - actualRpm);
        return feedforwardVolts + feedbackVolts;
    }

    private double readBatteryVoltage() {
        double lowestValidVoltage = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.getAll(VoltageSensor.class)) {
            double voltage = sensor.getVoltage();
            if (isFinitePositive(voltage) && voltage < lowestValidVoltage) {
                lowestValidVoltage = voltage;
            }
        }
        return lowestValidVoltage == Double.POSITIVE_INFINITY ? 0.0 : lowestValidVoltage;
    }

    private void failSafe(String reason) {
        controllerFault = reason;
        motorState = targetRpm > 0.0 ? MotorState.SPINNING_UP : MotorState.OFF;
        setMotorPowers(0.0, 0.0);
    }

    /**
     * Open-loop power for both wheels. This also stops them from the hub PIDF: zero power
     * in {@code RUN_WITHOUT_ENCODER} lets the wheels coast, where a zero speed target in
     * {@code RUN_USING_ENCODER} could make the hub brake them.
     */
    private void setMotorPowers(double leftPower, double rightPower) {
        setRunMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftPowerCommand = leftPower;
        rightPowerCommand = rightPower;
        leftVoltageCommand = leftPower * batteryVoltage;
        rightVoltageCommand = rightPower * batteryVoltage;
        leftMotor.setPower(leftPower);
        rightMotor.setPower(rightPower);
    }

    private static double ticksPerSecToRpm(double ticksPerSec, double ticksPerRev) {
        return ticksPerSec * 60.0 / ticksPerRev;
    }

    private static boolean isFinite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }

    private static boolean isFinitePositive(double value) {
        return isFinite(value) && value > 0.0;
    }

    private static boolean isFiniteNonNegative(double value) {
        return isFinite(value) && value >= 0.0;
    }

    private static double clip(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }

    public boolean isGateOpen() {
        return gateOpen;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    /** @return true if the hub's velocity PIDF is holding the speed, false for Ks/Kv/Kp */
    public boolean isUsingHubPidf() {
        return usingHubPidf;
    }

    /**
     * @return the left wheel P in use: the hub P, or with the custom controller its Kp in
     *         volts per RPM of error
     */
    public double getLeftKp() {
        return usingHubPidf ? leftHubP() : OuttakeControllerConfig.LEFT_KP_VOLTS_PER_RPM;
    }

    /**
     * @return the right wheel P in use: the hub P, or with the custom controller its Kp in
     *         volts per RPM of error
     */
    public double getRightKp() {
        return usingHubPidf ? rightHubP() : OuttakeControllerConfig.RIGHT_KP_VOLTS_PER_RPM;
    }

    public double getLeftRpm() {
        return measuredLeftRpm;
    }

    public double getRightRpm() {
        return measuredRightRpm;
    }

    public double getCurrentRpm() {
        return (measuredLeftRpm + measuredRightRpm) / 2.0;
    }

    public double getLeftRpmError() {
        return targetRpm - measuredLeftRpm;
    }

    public double getRightRpmError() {
        return targetRpm - measuredRightRpm;
    }

    public double getLeftPowerCommand() {
        return leftPowerCommand;
    }

    public double getRightPowerCommand() {
        return rightPowerCommand;
    }

    public double getLeftVoltageCommand() {
        return leftVoltageCommand;
    }

    public double getRightVoltageCommand() {
        return rightVoltageCommand;
    }

    public double getBatteryVoltage() {
        return batteryVoltage;
    }

    public String getControllerFault() {
        return controllerFault;
    }

    public boolean atSpeed() {
        return motorState == MotorState.AT_SPEED;
    }

    public MotorState getMotorState() {
        return motorState;
    }
}
