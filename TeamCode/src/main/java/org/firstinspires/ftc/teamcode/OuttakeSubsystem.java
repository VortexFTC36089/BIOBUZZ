package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;

/**
 * Dual-motor outtake controlled by custom voltage feedforward, proportional velocity
 * feedback and a slow speed trim, with a manually controlled game-piece gate.
 *
 * <p>Call {@link #update()} once per OpMode loop. The motors run in
 * {@code RUN_WITHOUT_ENCODER}; encoder velocity is measured in ticks/second and
 * converted to RPM using {@link RobotConstants.Outtake#TICKS_PER_REV}. This
 * subsystem does not use the hub's velocity PIDF controller.
 */
public class OuttakeSubsystem {

    public enum MotorState {
        OFF,
        SPINNING_UP,
        AT_SPEED
    }

    private final DcMotorEx leftMotor;
    private final DcMotorEx rightMotor;
    private final Servo gateServo;
    private final HardwareMap hardwareMap;

    private boolean gateOpen;
    private boolean gateRequestedOpen;
    private MotorState motorState = MotorState.OFF;
    private double targetRpm;
    /** Kp of the current shot, for both wheels; 0 uses OuttakeControllerConfig. */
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

    /** Speed trim of each wheel, in volts (see OuttakeControllerConfig.KI_VOLTS_PER_RPM_SECOND). */
    private double leftTrimVolts;
    private double rightTrimVolts;
    /** Time of the last {@link #update()}, or 0 before the first one. */
    private long lastUpdateNanos;
    /** Wheel speeds averaged over OuttakeControllerConfig.AVERAGE_RPM_SECONDS. */
    private double averageLeftRpm;
    private double averageRightRpm;
    private boolean averageInitialized;
    /** Lowest speed of the two wheels' average since the gate last opened, and the target then. */
    private double volleyLowestRpm = Double.NaN;
    private double volleyTargetRpm = Double.NaN;

    public OuttakeSubsystem(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
        leftMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.Outtake.LEFT_MOTOR);
        rightMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.Outtake.RIGHT_MOTOR);

        leftMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        rightMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        leftMotor.setDirection(DcMotorEx.Direction.FORWARD);
        rightMotor.setDirection(DcMotorEx.Direction.REVERSE);
        leftMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        rightMotor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        leftMotor.setPower(0.0);
        rightMotor.setPower(0.0);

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
        if (gateOpen) {
            // A new volley: start its lowest-speed record again.
            volleyLowestRpm = Double.NaN;
            volleyTargetRpm = targetRpm;
        }
        gateServo.setPosition(gateOpen
                ? RobotConstants.Outtake.GATE_OPEN_POSITION
                : RobotConstants.Outtake.GATE_CLOSED_POSITION);
    }

    /** Uses the dashboard-configurable default target RPM. */
    public void outtake() {
        setTargetRpm(RobotConstants.Outtake.TARGET_RPM);
    }

    /**
     * Uses the RPM and Kp that {@link ShooterRPMTable} gives for the robot's distance to
     * the hive.
     *
     * @param pose current robot pose from the follower
     */
    public void outtakeFrom(Pose pose) {
        outtakeAt(ShooterRPMTable.rpmFor(pose), ShooterRPMTable.kpFor(pose));
    }

    /**
     * Uses a given RPM and Kp.
     *
     * @param rpm target flywheel speed
     * @param kp  volts per RPM of error for both wheels; 0 uses
     *            {@link OuttakeControllerConfig}
     */
    public void outtakeAt(double rpm, double kp) {
        setTargetRpm(rpm);
        shotKp = kp;
    }

    /**
     * Requests a non-negative flywheel speed, using the Kp values in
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
     * Samples encoders and battery voltage, updates the custom controller, and
     * writes both motor powers. Call once per OpMode loop.
     */
    public void update() {
        update(System.nanoTime());
    }

    /** {@link #update()} with the time passed in. */
    void update(long nowNanos) {
        applyGate();

        // Time since the last update, for the speed trim and the averaged speed. 0 on the
        // first update and after a stalled loop, where it would be meaningless.
        double dtSeconds = lastUpdateNanos == 0L ? 0.0 : (nowNanos - lastUpdateNanos) / 1e9;
        lastUpdateNanos = nowNanos;
        if (!(dtSeconds > 0.0) || dtSeconds > 0.25) {
            dtSeconds = 0.0;
        }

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
        updateAverageRpm(dtSeconds);
        if (gateOpen) {
            double bothWheels = (measuredLeftRpm + measuredRightRpm) / 2.0;
            if (Double.isNaN(volleyLowestRpm) || bothWheels < volleyLowestRpm) {
                volleyLowestRpm = bothWheels;
            }
        }

        if (targetRpm <= 0.0) {
            controllerFault = "";
            motorState = MotorState.OFF;
            resetTrim();
            setMotorPowers(0.0, 0.0);
            return;
        }

        if (!validControllerConfiguration()) {
            failSafe("Invalid Ks/Kv/Kp or maximum-output setting");
            return;
        }

        batteryVoltage = readBatteryVoltage();
        if (!isFinitePositive(batteryVoltage)) {
            failSafe("No valid battery voltage reading");
            return;
        }

        double maxPower = OuttakeControllerConfig.MAX_OUTPUT;
        double maxVolts = maxPower * batteryVoltage;
        double leftBaseVolts = calculateCommandVoltage(
                OuttakeControllerConfig.LEFT_KS_VOLTS,
                OuttakeControllerConfig.LEFT_KV_VOLTS_PER_RPM,
                getLeftKp(),
                filteredLeftRpm);
        double rightBaseVolts = calculateCommandVoltage(
                OuttakeControllerConfig.RIGHT_KS_VOLTS,
                OuttakeControllerConfig.RIGHT_KV_VOLTS_PER_RPM,
                getRightKp(),
                filteredRightRpm);
        leftTrimVolts = nextTrim(leftTrimVolts, targetRpm - filteredLeftRpm,
                leftBaseVolts, maxVolts, dtSeconds);
        rightTrimVolts = nextTrim(rightTrimVolts, targetRpm - filteredRightRpm,
                rightBaseVolts, maxVolts, dtSeconds);
        double leftVolts = leftBaseVolts + leftTrimVolts;
        double rightVolts = rightBaseVolts + rightTrimVolts;
        if (!isFinite(leftVolts) || !isFinite(rightVolts)) {
            failSafe("Controller voltage calculation is not finite");
            return;
        }

        leftPowerCommand = clip(leftVolts / batteryVoltage, 0.0, maxPower);
        rightPowerCommand = clip(rightVolts / batteryVoltage, 0.0, maxPower);
        leftVoltageCommand = leftPowerCommand * batteryVoltage;
        rightVoltageCommand = rightPowerCommand * batteryVoltage;
        leftMotor.setPower(leftPowerCommand);
        rightMotor.setPower(rightPowerCommand);

        controllerFault = "";
        motorState = stateForMeasuredSpeed();

        // Record of each volley, to see how far the wheels slow down between balls.
        if (gateOpen) {
            RobotLog.ii("SHOTLOG", "target=%.0f left=%.0f right=%.0f powerL=%.2f powerR=%.2f battery=%.1f",
                    targetRpm, measuredLeftRpm, measuredRightRpm,
                    leftPowerCommand, rightPowerCommand, batteryVoltage);
        }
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

    /**
     * The speed trim for the next loop: the old trim moved by Ki x error x time. It stands
     * still while a volley is running (gate open), while the wheel is far from the target
     * (spinning up, or just hit by a ball) and while the motor is already at its limit in
     * that direction, so it only ever learns the steady error.
     *
     * @param trimVolts  the trim now
     * @param errorRpm   target minus measured speed
     * @param baseVolts  Ks + Kv + Kp voltage, without the trim
     * @param maxVolts   the most the motor can be given right now
     * @param dtSeconds  time since the last loop, 0 if unknown
     */
    private double nextTrim(double trimVolts, double errorRpm, double baseVolts,
                            double maxVolts, double dtSeconds) {
        double ki = OuttakeControllerConfig.KI_VOLTS_PER_RPM_SECOND;
        double zone = OuttakeControllerConfig.TRIM_ZONE_RPM;
        double limit = OuttakeControllerConfig.TRIM_MAX_VOLTS;
        if (!isFinitePositive(ki) || !isFinitePositive(limit)) {
            return 0.0;
        }
        if (gateOpen || dtSeconds <= 0.0 || !isFinite(errorRpm) || !isFinite(baseVolts)
                || !isFinitePositive(zone) || Math.abs(errorRpm) > zone) {
            return clip(trimVolts, -limit, limit);
        }
        double volts = baseVolts + trimVolts;
        boolean atLimit = (volts >= maxVolts && errorRpm > 0.0) || (volts <= 0.0 && errorRpm < 0.0);
        if (atLimit) {
            return clip(trimVolts, -limit, limit);
        }
        return clip(trimVolts + ki * errorRpm * dtSeconds, -limit, limit);
    }

    private void resetTrim() {
        leftTrimVolts = 0.0;
        rightTrimVolts = 0.0;
    }

    /** Moves the averaged speeds toward the measured ones. */
    private void updateAverageRpm(double dtSeconds) {
        double seconds = OuttakeControllerConfig.AVERAGE_RPM_SECONDS;
        if (!averageInitialized || !isFinitePositive(seconds) || dtSeconds <= 0.0) {
            // Start from the measured speed; with no usable time step, do not average.
            if (!averageInitialized || !isFinitePositive(seconds)) {
                averageLeftRpm = measuredLeftRpm;
                averageRightRpm = measuredRightRpm;
                averageInitialized = true;
            }
            return;
        }
        double weight = 1.0 - Math.exp(-dtSeconds / seconds);
        averageLeftRpm += weight * (measuredLeftRpm - averageLeftRpm);
        averageRightRpm += weight * (measuredRightRpm - averageRightRpm);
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

    private void setMotorPowers(double leftPower, double rightPower) {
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

    /** @return the left wheel Kp in use, in volts per RPM of error */
    public double getLeftKp() {
        return shotKp > 0.0 ? shotKp : OuttakeControllerConfig.LEFT_KP_VOLTS_PER_RPM;
    }

    /** @return the right wheel Kp in use, in volts per RPM of error */
    public double getRightKp() {
        return shotKp > 0.0 ? shotKp : OuttakeControllerConfig.RIGHT_KP_VOLTS_PER_RPM;
    }

    public double getLeftRpm() {
        return measuredLeftRpm;
    }

    public double getRightRpm() {
        return measuredRightRpm;
    }

    /** @return the left wheel speed averaged over about half a second, steadier than {@link #getLeftRpm()} */
    public double getAverageLeftRpm() {
        return averageLeftRpm;
    }

    /** @return the right wheel speed averaged over about half a second */
    public double getAverageRightRpm() {
        return averageRightRpm;
    }

    /** @return the left wheel's speed trim in volts */
    public double getLeftTrimVolts() {
        return leftTrimVolts;
    }

    /** @return the right wheel's speed trim in volts */
    public double getRightTrimVolts() {
        return rightTrimVolts;
    }

    /**
     * @return the lowest speed (both wheels averaged) since the gate last opened, or NaN
     *         before the first volley. It shows how far the balls slow the wheels down.
     */
    public double getVolleyLowestRpm() {
        return volleyLowestRpm;
    }

    /** @return the target RPM when the gate last opened, or NaN before the first volley */
    public double getVolleyTargetRpm() {
        return volleyTargetRpm;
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
