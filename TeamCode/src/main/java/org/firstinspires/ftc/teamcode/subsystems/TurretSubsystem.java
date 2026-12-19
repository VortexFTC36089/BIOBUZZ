package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.RobotConstants;


/**
 * Turret that tracks the Red HIVE from the Pedro Pathing pose.
 *
 * <h3>Hardware</h3>
 * <ul>
 *   <li>goBILDA 2.75:1 gear-driven turret, turned by two goBILDA Super Speed servos in
 *       continuous-rotation mode ({@link #SERVO_LEFT_NAME}, {@link #SERVO_RIGHT_NAME}).</li>
 *   <li>REV Through Bore Encoder V2 (8192 ticks per revolution) plugged into the encoder
 *       socket of the front right drive motor port. This class only READS that port: it
 *       never changes the motor's mode, direction or power, so the drivetrain is not
 *       disturbed.</li>
 * </ul>
 *
 * <h3>Zero</h3>
 * The encoder is relative. Zero is where the turret points when this object is built, or
 * when {@link #resetEncoderZero()} is called. The turret must point straight ahead on the
 * robot at that moment.
 *
 * <h3>Signs</h3>
 * Positive turret angle, positive ticks and positive power are all counterclockwise seen
 * from above (the same direction as a positive Pedro heading). If the turret runs away
 * from the target instead of toward it, flip {@link #ENCODER_REVERSED} or both
 * {@code SERVO_*_REVERSED} flags.
 *
 * <p>The servos get no power until the first {@link #update(Pose)}.
 */
@Configurable
public class TurretSubsystem {

    /** Which Red HIVE CELL the turret is aiming at. */
    public enum TargetCell {
        AUDIENCE,
        SCORING
    }

    // ---- Field (inches, origin at the bottom-left corner of the 144 x 144 field) ----
    public static double TARGET_X_INCHES = 59.25;
    public static double AUDIENCE_CELL_Y_INCHES = 62.58;
    public static double SCORING_CELL_Y_INCHES = 81.42;
    /** Robot Y below this aims at the Audience CELL, otherwise the Scoring CELL. */
    public static double FIELD_CENTER_Y_INCHES = 72.0;

    // ---- Hardware names (Robot Configuration on the Driver Station) ----
    public static final String SERVO_LEFT_NAME = "turretServoLeft";
    public static final String SERVO_RIGHT_NAME = "turretServoRight";
    /** Motor port whose encoder socket the turret encoder is plugged into (front right). */
    public static final String ENCODER_PORT_NAME = RobotConstants.Drive.FRONT_RIGHT;

    public static boolean SERVO_LEFT_REVERSED = true;
    public static boolean SERVO_RIGHT_REVERSED = true;
    /** Set so that turning the turret counterclockwise by hand makes the ticks go UP. */
    public static boolean ENCODER_REVERSED = true;

    // ---- Encoder resolution ----
    public static final double ENCODER_TICKS_PER_REV = 8192.0;
    public static final double GEAR_RATIO = 2.75;
    /** 8192 * 2.75 = 22528 ticks per full turret turn. */
    public static final double TICKS_PER_TURRET_REV = ENCODER_TICKS_PER_REV * GEAR_RATIO;
    /** 62.57777778 ticks per degree. */
    public static final double TICKS_PER_DEGREE = TICKS_PER_TURRET_REV / 360.0;

    // ---- PID (error in ticks, output is servo power) ----
    public static double KP = 0.0006;
    public static double KI = 0.0;
    public static double KD = 0.00002;
    /** No power is applied while the error is inside this many ticks. */
    public static double DEADBAND_TICKS = 10.0;
    /** Largest power the servos are ever given. */
    public static double MAX_POWER = 1.0;
    /**
     * Smallest power given outside the deadband, so a small error still moves the servos.
     * Set to 0 to use the plain PID output. Lower it if the turret shakes at the target.
     */
    public static double MIN_POWER = 0.125;
    /** The integral term can add at most this much power. */
    public static double MAX_INTEGRAL_POWER = 0.2;

    private final CRServo servoLeft;
    private final CRServo servoRight;
    private final DcMotorEx encoderPort;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private boolean firstUpdate = true;
    private double integralTicksSeconds;
    private double previousTickError;

    /** Raw encoder count that means "turret straight ahead". */
    private int zeroRawTicks;

    private TargetCell targetCell = TargetCell.AUDIENCE;
    private double targetY = AUDIENCE_CELL_Y_INCHES;
    private double relativeAngleDeg;
    private double targetTicks;
    private int currentTicks;
    private double tickError;
    private double power;

    public TurretSubsystem(HardwareMap hardwareMap) {
        servoLeft = hardwareMap.get(CRServo.class, SERVO_LEFT_NAME);
        servoRight = hardwareMap.get(CRServo.class, SERVO_RIGHT_NAME);
        // Read-only: the drivetrain owns this motor.
        encoderPort = hardwareMap.get(DcMotorEx.class, ENCODER_PORT_NAME);
        resetEncoderZero();
    }

    /** Makes the turret's current position the 0 reference (straight ahead). */
    public void resetEncoderZero() {
        zeroRawTicks = encoderPort.getCurrentPosition();
        currentTicks = 0;
        resetController();
    }

    /**
     * Aims at the Red HIVE from a Pedro pose. Call once per loop after
     * {@code follower.update()}.
     *
     * @param pose robot pose: x and y in inches, heading in radians
     */
    public void update(Pose pose) {
        update(pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    /**
     * Aims at the Red HIVE.
     *
     * @param robotX          inches from the left field wall
     * @param robotY          inches from the bottom field wall
     * @param robotHeadingDeg degrees, counterclockwise positive
     */
    public void update(double robotX, double robotY, double robotHeadingDeg) {
        // 1-2. Pick the CELL on the robot's half of the field.
        if (robotY < FIELD_CENTER_Y_INCHES) {
            targetCell = TargetCell.AUDIENCE;
            targetY = AUDIENCE_CELL_Y_INCHES;
        } else {
            targetCell = TargetCell.SCORING;
            targetY = SCORING_CELL_Y_INCHES;
        }

        // 3. Field angle from the robot to the target.
        double fieldAngleRad = Math.atan2(targetY - robotY, TARGET_X_INCHES - robotX);

        // 4. Angle relative to the robot, in [-180, 180].
        relativeAngleDeg = normalizeDegrees(Math.toDegrees(fieldAngleRad) - robotHeadingDeg);

        // 5. Target in ticks.
        targetTicks = (relativeAngleDeg / 360.0) * TICKS_PER_TURRET_REV;

        // 6. Measured position.
        currentTicks = readTicks();

        // 7. PID on the tick error.
        tickError = targetTicks - currentTicks;
        power = calculatePower(tickError);
        setServoPower(power);
    }

    /** Reads the encoder without powering the servos. Safe to call on the init screen. */
    public void refresh() {
        currentTicks = readTicks();
    }

    /** Stops both servos and clears the controller. */
    public void stop() {
        power = 0.0;
        setServoPower(0.0);
        resetController();
    }

    private double calculatePower(double error) {
        double dt = loopTimer.seconds();
        loopTimer.reset();

        if (Math.abs(error) <= DEADBAND_TICKS) {
            integralTicksSeconds = 0.0;
            previousTickError = error;
            firstUpdate = false;
            return 0.0;
        }

        double derivative = 0.0;
        // Skip I and D on the first loop and after a long gap, where dt means nothing.
        if (!firstUpdate && dt > 0.0 && dt < 0.5) {
            integralTicksSeconds += error * dt;
            if (KI > 0.0) {
                double limit = MAX_INTEGRAL_POWER / KI;
                integralTicksSeconds = Range.clip(integralTicksSeconds, -limit, limit);
            }
            derivative = (error - previousTickError) / dt;
        }
        firstUpdate = false;
        previousTickError = error;

        double output = KP * error + KI * integralTicksSeconds + KD * derivative;
        if (Math.abs(output) < MIN_POWER) {
            output = Math.signum(error) * MIN_POWER;
        }
        return Range.clip(output, -MAX_POWER, MAX_POWER);
    }

    private void resetController() {
        firstUpdate = true;
        integralTicksSeconds = 0.0;
        previousTickError = 0.0;
        loopTimer.reset();
    }

    private int readTicks() {
        int ticks = encoderPort.getCurrentPosition() - zeroRawTicks;
        return ENCODER_REVERSED ? -ticks : ticks;
    }

    private void setServoPower(double value) {
        servoLeft.setPower(SERVO_LEFT_REVERSED ? -value : value);
        servoRight.setPower(SERVO_RIGHT_REVERSED ? -value : value);
    }

    private static double normalizeDegrees(double degrees) {
        double wrapped = degrees % 360.0;
        if (wrapped > 180.0) {
            wrapped -= 360.0;
        } else if (wrapped < -180.0) {
            wrapped += 360.0;
        }
        return wrapped;
    }

    public TargetCell getTargetCell() {
        return targetCell;
    }

    public double getTargetX() {
        return TARGET_X_INCHES;
    }

    public double getTargetY() {
        return targetY;
    }

    /** @return angle the turret is asked to point at, degrees from straight ahead */
    public double getRelativeAngleDeg() {
        return relativeAngleDeg;
    }

    /** @return measured turret angle, degrees from straight ahead */
    public double getCurrentAngleDeg() {
        return currentTicks / TICKS_PER_DEGREE;
    }

    public int getCurrentTicks() {
        return currentTicks;
    }

    public double getTargetTicks() {
        return targetTicks;
    }

    public double getTickError() {
        return tickError;
    }

    /** @return last power sent to the servos, counterclockwise positive */
    public double getPower() {
        return power;
    }

    public boolean isOnTarget() {
        return Math.abs(tickError) <= DEADBAND_TICKS;
    }
}
