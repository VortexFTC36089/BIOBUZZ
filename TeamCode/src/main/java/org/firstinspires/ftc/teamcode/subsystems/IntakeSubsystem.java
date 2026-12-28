package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.IntakeFullDetector;
import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * Intake and transfer subsystem with independent control of the intake and
 * transfer motors.
 *
 * <p>OpModes should call {@link #intake()}, {@link #reverse()}, or
 * {@link #stopIntake()} for the intake motor, and {@link #transfer()},
 * {@link #reverseTransfer()}, or {@link #stopTransfer()} for the transfer
 * motor, then call {@link #update()} once per loop so motor powers always
 * match the requested states. {@link #stop()} stops both motors and is always
 * safe to call from OpMode {@code stop()}.
 *
 * <p>Hardware:
 * <ul>
 *    <li>One intake {@link DcMotorEx} named {@link RobotConstants.Intake#MOTOR}</li>
 *    <li>One transfer {@link DcMotorEx} named {@link RobotConstants.Intake#TRANSFER_MOTOR}</li>
 * </ul>
 */
public class IntakeSubsystem {

    /**
     * What the intake motor is doing this loop.
     */
    public enum IntakeState {
        OFF,
        INTAKING,
        REVERSING
    }

    /**
     * What the transfer motor is doing this loop.
     */
    public enum TransferState {
        OFF,
        TRANSFERRING,
        REVERSING
    }

    private final DcMotorEx motor;
    private final DcMotorEx transferMotor;
    /** The hub's battery voltage reading, for {@link #getIntakeCurrentAmpsCompensated()}; null if none. */
    private final VoltageSensor batteryVoltage;
    private double lastBatteryVolts = 0.0;
    private IntakeState state;
    private TransferState transferState;
    private double appliedTransferKp;
    private double appliedTransferKi;
    private double appliedTransferKd;
    private double appliedTransferKf;

    /**
     * Finds the intake and transfer motors and puts both in a known-safe configuration.
     *
     * @param hardwareMap FTC hardware map from the running OpMode
     */
    public IntakeSubsystem(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, RobotConstants.Intake.MOTOR);
        transferMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.Intake.TRANSFER_MOTOR);
        java.util.Iterator<VoltageSensor> voltageSensors = hardwareMap.voltageSensor.iterator();
        batteryVoltage = voltageSensors.hasNext() ? voltageSensors.next() : null;

        // Brake so a game piece does not coast out when we command stop.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // TODO(team): verify directions — FORWARD means positive power intakes/transfers
        // NOTE: the turret's through-bore encoder borrows the encoder socket of a motor
        // port that does not use its own encoder (RobotConstants.Turret.ENCODER_PORT), and
        // the intake port is one of the candidates. Changing the intake direction here is
        // safe for the turret, but never use RUN_USING_ENCODER, STOP_AND_RESET_ENCODER or
        // setVelocity() on the motor named by ENCODER_PORT: that would run that motor on
        // the turret angle or wipe the turret zero.
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        // Intake runs without encoder (percent power)
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Transfer runs using encoder with PIDF velocity control
        transferMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transferMotor.setVelocityPIDFCoefficients(
                RobotConstants.Intake.TRANSFER_KP,
                RobotConstants.Intake.TRANSFER_KI,
                RobotConstants.Intake.TRANSFER_KD,
                RobotConstants.Intake.TRANSFER_KF
        );
        appliedTransferKp = RobotConstants.Intake.TRANSFER_KP;
        appliedTransferKi = RobotConstants.Intake.TRANSFER_KI;
        appliedTransferKd = RobotConstants.Intake.TRANSFER_KD;
        appliedTransferKf = RobotConstants.Intake.TRANSFER_KF;

        state = IntakeState.OFF;
        transferState = TransferState.OFF;
        motor.setPower(0.0);
        transferMotor.setPower(0.0);
    }

    // ---- Intake Motor Controls ----

    /**
     * Starts pulling game elements in with the intake motor at
     * {@link RobotConstants.Intake#INTAKE_POWER}.
     *
     * <p>Takes effect on the next {@link #update()}.</p>
     */
    public void intake() {
        state = IntakeState.INTAKING;
    }

    /**
     * Starts pushing game elements out with the intake motor at
     * {@link RobotConstants.Intake#OUTTAKE_POWER}.
     *
     * <p>Takes effect on the next {@link #update()}.</p>
     */
    public void reverse() {
        state = IntakeState.REVERSING;
    }

    /**
     * Stops only the intake motor while leaving the transfer motor state unchanged.
     *
     * <p>Takes effect on the next {@link #update()}.</p>
     */
    public void stopIntake() {
        state = IntakeState.OFF;
    }

    /**
     * Toggles the intake motor between {@link IntakeState#INTAKING} and {@link IntakeState#OFF}.
     */
    public void toggleIntake() {
        if (state == IntakeState.INTAKING) {
            stopIntake();
        } else {
            intake();
        }
    }

    // ---- Transfer Motor Controls ----

    /**
     * Runs the transfer motor forward using target RPM converted to ticks per second.
     *
     * <p>Takes effect on the next {@link #update()}.</p>
     */
    public void transfer() {
        transferState = TransferState.TRANSFERRING;
    }

    /**
     * Runs the transfer motor in reverse using target RPM.
     *
     * <p>Takes effect on the next {@link #update()}.</p>
     */
    public void reverseTransfer() {
        transferState = TransferState.REVERSING;
    }

    /**
     * Stops only the transfer motor while leaving the intake motor state unchanged.
     *
     * <p>Takes effect on the next {@link #update()}.</p>
     */
    public void stopTransfer() {
        transferState = TransferState.OFF;
    }

    /**
     * Requests zero power on both intake and transfer motors. Always safe to
     * call, including from OpMode {@code stop()}.
     *
     * <p>Takes effect on the next {@link #update()}.</p>
     */
    public void stop() {
        state = IntakeState.OFF;
        transferState = TransferState.OFF;
    }

    /**
     * Writes motor powers and velocities for the current states to the intake and transfer
     * motors independently.
     *
     * <p>Call once per OpMode loop. Powers and RPM come from {@link RobotConstants}
     * so TeleOp never hardcodes a number.
     */
    public void update() {
        updateTransferPidfIfChanged();

        switch (state) {
            case INTAKING:
                motor.setPower(RobotConstants.Intake.INTAKE_POWER);
                break;
            case REVERSING:
                motor.setPower(RobotConstants.Intake.OUTTAKE_POWER);
                break;
            case OFF:
            default:
                motor.setPower(0.0);
                break;
        }

        switch (transferState) {
            case TRANSFERRING:
                double transferTicksPerSec = (RobotConstants.Intake.TRANSFER_TARGET_RPM
                        * RobotConstants.Intake.TRANSFER_TICKS_PER_REV) / 60.0;
                transferMotor.setVelocity(transferTicksPerSec);
                break;
            case REVERSING:
                double reverseTicksPerSec = (RobotConstants.Intake.TRANSFER_TARGET_RPM
                        * RobotConstants.Intake.TRANSFER_TICKS_PER_REV) / 60.0;
                transferMotor.setVelocity(-reverseTicksPerSec);
                break;
            case OFF:
            default:
                transferMotor.setPower(0.0);
                break;
        }
    }

    private void updateTransferPidfIfChanged() {
        double kp = RobotConstants.Intake.TRANSFER_KP;
        double ki = RobotConstants.Intake.TRANSFER_KI;
        double kd = RobotConstants.Intake.TRANSFER_KD;
        double kf = RobotConstants.Intake.TRANSFER_KF;
        if (kp == appliedTransferKp && ki == appliedTransferKi
                && kd == appliedTransferKd && kf == appliedTransferKf) {
            return;
        }

        transferMotor.setVelocityPIDFCoefficients(kp, ki, kd, kf);
        appliedTransferKp = kp;
        appliedTransferKi = ki;
        appliedTransferKd = kd;
        appliedTransferKf = kf;
    }

    /**
     * @return current requested intake motor state ({@code OFF}, {@code INTAKING}, or {@code REVERSING})
     */
    public IntakeState getState() {
        return state;
    }

    /**
     * @return current requested transfer motor state ({@code OFF}, {@code TRANSFERRING}, or {@code REVERSING})
     */
    public TransferState getTransferState() {
        return transferState;
    }

    /**
     * Asks the hub how much current the intake motor is pulling right now. The motor pulls
     * more the harder it has to work, so this shows when the intake is straining against
     * balls that cannot move on (see {@link IntakeFullDetector}).
     *
     * <p>Unlike the other getters this is a question to the hub that takes a few
     * milliseconds, so call it at most once per loop, and only on loops that use the value.
     * It works without an encoder cable on the intake motor.
     *
     * @return intake motor current in amps; 0 if the hub did not answer
     */
    public double getIntakeCurrentAmps() {
        return motor.getCurrent(CurrentUnit.AMPS);
    }

    /**
     * The intake current scaled to what it would be at
     * {@link RobotConstants.Intake#FULL_REFERENCE_VOLTS}. A motor straining against a ball
     * pulls current in proportion to the battery voltage, so the same 4 balls read lower on a
     * tired battery than on a fresh one. Scaling every reading to one voltage lets one
     * {@link RobotConstants.Intake#FULL_CURRENT_AMPS} work on any battery.
     *
     * <p>Returns the plain reading when {@link RobotConstants.Intake#FULL_VOLTAGE_COMPENSATION}
     * is false or the voltage cannot be read. Two questions to the hub (current and voltage),
     * so call it at most once per loop, and only on loops that use it.
     *
     * @return intake current in amps, as if the battery were at the reference voltage
     */
    public double getIntakeCurrentAmpsCompensated() {
        double amps = getIntakeCurrentAmps();
        if (!RobotConstants.Intake.FULL_VOLTAGE_COMPENSATION || batteryVoltage == null) {
            lastBatteryVolts = 0.0;
            return amps;
        }
        double volts = batteryVoltage.getVoltage();
        lastBatteryVolts = volts;
        double reference = RobotConstants.Intake.FULL_REFERENCE_VOLTS;
        // A reading of 0 (no answer) or a wild value must not blow the current up.
        if (!(volts >= 8.0 && volts <= 15.0) || !(reference > 0.0)) {
            return amps;
        }
        return amps * reference / volts;
    }

    /**
     * @return battery voltage read by the last {@link #getIntakeCurrentAmpsCompensated()},
     *         0 if it was not read
     */
    public double getLastBatteryVolts() {
        return lastBatteryVolts;
    }

    /**
     * Reads the transfer encoder.
     *
     * @return measured transfer speed in RPM, negative while running in reverse
     */
    public double getTransferRpm() {
        return transferMotor.getVelocity() * 60.0 / RobotConstants.Intake.TRANSFER_TICKS_PER_REV;
    }
}