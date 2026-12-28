package org.firstinspires.ftc.teamcode.subsystems;


import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;


import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.homing.TurretAngleTable;


/**
 * Field-centric turret driven by TWO continuous-rotation servos, continuously
 * aiming at a field coordinate (the hive) using the Pedro Pathing pose.
 *
 * <h3>Hardware</h3>
 * <ul>
 *   <li>Two {@link CRServo}s ({@code SERVO_LEFT}, {@code SERVO_RIGHT}) that BOTH push the
 *       turret in the same direction (set the reversed flags in RobotConstants).</li>
 *   <li>A REV Through Bore Encoder V2 geared to the turret. Its cable is plugged
 *       into the encoder socket of an existing motor port ({@code ENCODER_PORT}), and the
 *       count is read through that motor. Turret updates only READ the encoder; the
 *       autonomous-start reset helper temporarily resets its count and restores its mode.
 *       The motor's own direction setting does not affect the turret angle.</li>
 * </ul>
 *
 * <h3>The encoder is the only feedback</h3>
 * HOME and TRACKING aim with the measured angle. If {@code ENCODER_PORT} names the wrong
 * motor port (or the cable is out) the measured angle never changes, the error never
 * shrinks, and the servos would turn the turret in circles forever. This class therefore
 * watches the count whenever it drives the servos and stops them with a message on the
 * Driver Station when the count does not follow. MANUAL jog is open-loop and keeps
 * working without the encoder.
 *
 * <h3>Settling (no jitter at the target)</h3>
 * The turret has a minimum correction power (a servo cannot move at less than its dead
 * zone), so a correction is always a fixed-size kick no matter how small the error is.
 * With a single tolerance that kick can carry the turret across the whole tolerance band
 * and the turret then kicks back, again and again. The aimed state therefore has
 * HYSTERESIS: the turret stops once it is inside
 * {@link RobotConstants.Turret#ANGLE_TOLERANCE_DEGREES} and stays stopped until the error
 * grows beyond {@link RobotConstants.Turret#ANGLE_EXIT_TOLERANCE_DEGREES}. The wider exit
 * band applies only while the target is NOT moving: while the chassis is turning or driving
 * past the hive the tight tolerance applies in both directions, so tracking stays as tight
 * as before. The "target is moving" test has hysteresis too, so a target speed that hovers
 * around the threshold does not toggle between feedforward and no power every few loops.
 *
 * <p>The hysteresis cannot help if ONE correction kick (the speed at
 * {@link RobotConstants.Turret#MIN_COMMAND_POWER} times the loop period, plus coast) is
 * larger than the exit band: the turret then still jumps from one side of the band to the
 * other. In that case make the kick smaller (lower MIN_COMMAND_POWER, shorter loop) or widen
 * the exit tolerance.
 *
 * <h3>Zero</h3>
 * The encoder is relative, so "0" is wherever the turret points when this object is
 * created (OpMode INIT) or when {@link #resetAngle()} is called, and the turret must be
 * pointing straight forward at that moment, UNLESS the OpMode then calls
 * {@link #restoreZero(int)} with a zero saved earlier (Main TeleOp does this straight
 * after an autonomous). After that the angle is MEASURED every loop, so moving the
 * turret by hand or bumping it does not lose the zero.
 *
 * <p>The servos are not commanded until the first {@link #update(Pose)}, so they stay
 * unpowered during INIT and the turret can be turned by hand to check the encoder.
 *
 * <h3>Live tuning from Panels</h3>
 * Every tunable value in {@link RobotConstants.Turret} is a non-final static field, and
 * {@code RobotConstants.Turret} is {@code @Configurable}, so Panels can change it while an
 * OpMode runs. Most values are read from there on every loop. The few this class keeps a
 * working copy of (extra controller gains, pivot offset, soft limits, home angle and the
 * direction flags) are picked up by {@code applyLiveConfig()} at the start of
 * {@link #update(Pose)} and {@link #refresh()}.
 */
public class TurretSubsystem {


    /**
     * Encoder counts per degree of turret travel, from the live
     * {@link RobotConstants.Turret#ENCODER_TO_TURRET_RATIO}. A ratio that is zero,
     * negative or not a number falls back to the gear ratio.
     */
    private static double encoderTicksPerDegree() {
        double ratio = RobotConstants.Turret.ENCODER_TO_TURRET_RATIO;
        if (!(ratio > 0.0) || Double.isInfinite(ratio)) {
            ratio = 1.0 / RobotConstants.Turret.GEAR_RATIO;
        }
        return RobotConstants.Turret.ENCODER_TICKS_PER_REV / ratio / 360.0;
    }


    /**
     * Physically resets the turret encoder count once at autonomous initialization.
     * Restores the shared motor port's previous run mode immediately afterward.
     */
    public static void resetEncoderCountAtAutonomousStart(HardwareMap hardwareMap) {
        DcMotorEx encoderMotor = hardwareMap.get(
                DcMotorEx.class, RobotConstants.Turret.ENCODER_PORT);
        DcMotor.RunMode previousMode = encoderMotor.getMode();
        try {
            encoderMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        } finally {
            encoderMotor.setMode(previousMode);
        }
    }


    /**
     * Turret power controller. The main term is NOT a plain proportional gain: it is the
     * turning speed profile from {@link TurretSubsystem#approachPower(double)} (full power
     * far away, then a tunable slow-down). On top of that this class adds the optional
     * integral and derivative terms and the velocity feedforward (kV), and it holds the
     * breakaway power (kF) used when only keeping pace with a moving target.
     */
    public static class PIDFController {
        private double kI;
        private double kD;
        private double kF;
        private double integralSum = 0.0;
        private double prevError = 0.0;
        private boolean firstUpdate = true;
        private final ElapsedTime timer = new ElapsedTime();


        public PIDFController(double kI, double kD, double kF) {
            this.kI = kI;
            this.kD = kD;
            this.kF = kF;
            timer.reset();
        }


        /**
         * @param angleError           signed angle error, radians (target minus measured)
         * @param approachPower        signed power from the turning speed profile for this error
         * @param targetVelocityRadSec target angular velocity, radians/second
         * @param kV                   velocity feedforward gain (power per rad/s)
         * @return servo power, not yet clipped
         */
        public double calculate(double angleError, double approachPower,
                                double targetVelocityRadSec, double kV) {
            double dt = timer.seconds();
            timer.reset();


            if (firstUpdate || dt <= 0.0 || dt > 0.5) {
                dt = 0.0;
                firstUpdate = false;
            }


            if (dt > 0.0 && kI != 0.0) {
                // Read live so Panels can change the limit while running.
                double maxIntegral = RobotConstants.Turret.MAX_INTEGRAL;
                integralSum = Range.clip(integralSum + angleError * dt, -maxIntegral, maxIntegral);
            }
            double iTerm = kI * integralSum;


            double derivative = (dt > 0.0) ? (angleError - prevError) / dt : 0.0;
            double dTerm = kD * derivative;
            prevError = angleError;


            double vTerm = kV * targetVelocityRadSec;


            return approachPower + iTerm + dTerm + vTerm;
        }


        /**
         * Power needed just to keep pace with a target moving at the given speed, with no
         * correction for angle error: velocity feedforward plus the breakaway power in the
         * direction of travel. Used while the turret is already inside tolerance.
         *
         * @param targetVelocityRadSec target angular velocity, radians/second
         * @param kV                   velocity feedforward gain (power per rad/s)
         * @return servo power, not yet clipped
         */
        public double feedforward(double targetVelocityRadSec, double kV) {
            return kV * targetVelocityRadSec + Math.signum(targetVelocityRadSec) * kF;
        }


        public void setGains(double kI, double kD, double kF) {
            this.kI = kI;
            this.kD = kD;
            this.kF = kF;
        }


        public void reset() {
            integralSum = 0.0;
            prevError = 0.0;
            firstUpdate = true;
            timer.reset();
        }


        /**
         * Restarts the loop timing but KEEPS the integral. Call while the PID output is
         * not being used (turret aimed) so the next {@link #calculate} does not see a
         * stale time step.
         */
        public void resetTiming() {
            firstUpdate = true;
            timer.reset();
        }
    }


    private final CRServo leftServo;
    private final CRServo rightServo;
    private final DcMotorEx turretEncoder;
    private final PIDFController pidfController;
    private final ElapsedTime targetVelTimer = new ElapsedTime();


    /** High-level turret operating mode. */
    public enum TurretMode {
        /** Continuously aims at the field target coordinate. */
        TRACKING,
        /**
         * Turns to and holds a fixed chassis-relative angle
         * ({@link RobotConstants.Turret#HOME_ANGLE_DEGREES} unless changed with
         * {@link #setHomeAngle(double)}).
         */
        HOME,
        /**
         * Operator control ({@link #jog(double)}): the servos get a fixed power while a
         * jog button is held and zero power otherwise. Open-loop, so it works even when
         * the encoder does not.
         */
        MANUAL,
        /** Servos commanded to zero power (stopped). */
        DISABLED
    }


    /** Power applied while in {@link TurretMode#MANUAL} (+ = counterclockwise). */
    private double manualPower = 0.0;


    // ---- Direction / encoder monitor ----
    // Runtime servo sign (+1 or -1). Flipped when the encoder moves AGAINST a sustained
    // commanded power: the servo and encoder directions disagree. Keeps a wrong flag
    // from turning the control loop into a runaway.
    private int servoSign = 1;
    private int autoFlipCount = 0;
    /** True once HOME/TRACKING was stopped by the monitor (see {@link #directionFault}). */
    private boolean encoderFault = false;
    /** With {@link #encoderFault}: true = direction kept flipping, false = count did not move. */
    private boolean directionFault = false;
    /** True if a manual jog moved the measured angle the wrong way (reported, not corrected). */
    private boolean jogDirectionMismatch = false;
    /** True once the encoder count has changed since this object was built. */
    private boolean encoderSeenMoving = false;
    private int ticksAtConstruction = 0;


    // Direction window: where the turret was when the command last changed direction.
    private double directionPowerSign = 0.0;
    private double directionStartAngleRad = 0.0;
    private double directionAllowedRad = 0.0;
    // Command reversals seen far from the target (turret buzzing opposite the target).
    private int farReversalCount = 0;
    private final ElapsedTime farReversalTimer = new ElapsedTime();
    // Stall window: the encoder count when the servos were last seen making progress.
    private double stallPowerSign = 0.0;
    private int stallStartTicks = 0;
    private final ElapsedTime stallTimer = new ElapsedTime();
    // Measured turret speed, for the direction window's coast allowance.
    private double previousMonitorAngleRad = 0.0;
    /** Turret speed measured from the encoder on the last update, radians/second (+ = CCW). */
    private double measuredVelocityRadSec = 0.0;
    private final ElapsedTime monitorLoopTimer = new ElapsedTime();


    private TurretMode mode = TurretMode.TRACKING;


    /** Chassis-relative angle (radians) held while in {@link TurretMode#HOME}. */
    private double homeAngleRad = Math.toRadians(RobotConstants.Turret.HOME_ANGLE_DEGREES);
    /** True from {@link #holdStartAngle()} until any mode change or the release. */
    private boolean holdingStartAngle = false;


    // Geometry
    private double xOffsetInches = RobotConstants.Turret.OFFSET_X_INCHES;
    private double yOffsetInches = RobotConstants.Turret.OFFSET_Y_INCHES;


    // Encoder zero. Stored as an offset instead of resetting the hub encoder, because the
    // encoder shares its port with a real motor and because this makes resetAngle() cheap
    // and safe to call at any time.
    private int zeroOffsetTicks = 0;
    private int lastEncoderTicks = 0;


    // Rotation soft limits (prevent wire binding)
    private boolean useSoftLimits = RobotConstants.Turret.USE_SOFT_LIMITS;
    private double minAngleRadians = Math.toRadians(RobotConstants.Turret.MIN_ANGLE_DEGREES);
    private double maxAngleRadians = Math.toRadians(RobotConstants.Turret.MAX_ANGLE_DEGREES);


    // Field target (hive) in Pedro Pathing inches. Until the first pose arrives it is the
    // bottom side; selectTargetSide() then reads the live values every loop.
    private double targetXInches = RobotConstants.Turret.BOTTOM_TARGET_X_INCHES;
    private double targetYInches = RobotConstants.Turret.BOTTOM_TARGET_Y_INCHES;


    // The hive has two sides. By default the side is picked from the robot's Y position.
    private boolean autoSelectSide = true;
    private boolean aimingAtTopSide = false;
    /** False until the side has been picked from a real pose (then hysteresis applies). */
    private boolean sideChosen = false;


    private double kV = RobotConstants.Turret.KV;


    // Internal tracking state
    private double previousTargetAngleRad = 0.0;
    private double targetAngularVelocityRadSec = 0.0; // low-pass filtered
    private double rawTargetVelocityRadSec = 0.0;     // unfiltered, this loop only
    private boolean firstTargetSample = true;
    /**
     * Latched "target is moving" flag, with hysteresis: it turns on above
     * {@link RobotConstants.Turret#TARGET_MOVING_THRESHOLD_DEG_SEC} and only turns off
     * again below half of that. A filtered target speed that hovers around a single
     * threshold would otherwise switch the on-target output between zero power and
     * feedforward every few loops.
     */
    private boolean targetMovingLatched = false;
    /** Last loop's {@link TurretAngleTable} tuning state, to spot a jump in the target. */
    private boolean wasTuning = false;
    private double previousTuningAngleDeg = 0.0;
    /**
     * Correction (degrees) used in place of the {@link TurretAngleTable} blend, or NaN to use
     * the table. See {@link #setSpotCorrectionDegrees(double)}.
     */
    private double spotCorrectionDeg = Double.NaN;
    private boolean enabled = true;


    private double currentAngleRad = 0.0;
    /** Robot heading from the last {@link #update(Pose)}, to turn the turret angle into a field angle. */
    private double robotHeadingRad = 0.0;
    private double targetGlobalAngleRad = 0.0;
    private double relativeTargetAngleRad = 0.0;
    private double angleErrorRad = 0.0;
    private double lastCommandedPower = 0.0;


    /**
     * True while the turret counts as aimed. Has hysteresis: it turns on inside
     * {@link RobotConstants.Turret#ANGLE_TOLERANCE_DEGREES} and, while the target is not
     * moving, stays on until the error exceeds
     * {@link RobotConstants.Turret#ANGLE_EXIT_TOLERANCE_DEGREES}.
     */
    private boolean onTarget = false;
    /** True if the last commanded angle had to be clipped to a soft limit. */
    private boolean targetClipped = false;

    /**
     * The angle the turret actually aims at. It follows the computed target only when that
     * moves by more than {@link RobotConstants.Turret#TARGET_HOLD_DEGREES} (or the target is
     * moving), so small pose noise does not make the turret twitch. See
     * {@link #driveToRelativeAngle(double)}.
     */
    private double heldTargetAngleRad = 0.0;
    private boolean haveHeldTarget = false;

    /** True while a shot is being fed: see {@link #setShotFreeze(boolean)}. */
    private boolean shotFreeze = false;


    // ---- Live tuning (Panels) ----
    // The RobotConstants.Turret values are non-final so Panels can edit them while an OpMode
    // runs. Most are read straight from there every loop. The few this class keeps a working
    // copy of are re-applied by applyLiveConfig(), but only when the configured value
    // CHANGED since the last look, so the setters (setGains, setMountingOffset, ...) keep
    // working until somebody edits the matching value in Panels.
    private double appliedKi = RobotConstants.Turret.KI;
    private double appliedKd = RobotConstants.Turret.KD;
    private double appliedKf = RobotConstants.Turret.KF;
    private double appliedKv = RobotConstants.Turret.KV;
    private double appliedOffsetX = RobotConstants.Turret.OFFSET_X_INCHES;
    private double appliedOffsetY = RobotConstants.Turret.OFFSET_Y_INCHES;
    private boolean appliedUseSoftLimits = RobotConstants.Turret.USE_SOFT_LIMITS;
    private double appliedMinAngleDeg = RobotConstants.Turret.MIN_ANGLE_DEGREES;
    private double appliedMaxAngleDeg = RobotConstants.Turret.MAX_ANGLE_DEGREES;
    private double appliedHomeAngleDeg = RobotConstants.Turret.HOME_ANGLE_DEGREES;
    private boolean appliedLeftReversed = RobotConstants.Turret.SERVO_LEFT_REVERSED;
    private boolean appliedRightReversed = RobotConstants.Turret.SERVO_RIGHT_REVERSED;
    private boolean appliedEncoderReversed = RobotConstants.Turret.ENCODER_REVERSED;
    private double appliedEncoderRatio = RobotConstants.Turret.ENCODER_TO_TURRET_RATIO;


    /**
     * Looks up both continuous servos and the encoder, and zeroes the angle where the
     * turret points now. That zero is only right if the turret is straight forward;
     * otherwise call {@link #restoreZero(int)} or {@link #resetAngle()} afterwards.
     *
     * <p>Nothing is commanded here: the servos stay unpowered until the first
     * {@link #update(Pose)}, and this constructor does not change the motor that shares
     * the encoder port.
     */
    public TurretSubsystem(HardwareMap hardwareMap) {
        leftServo = hardwareMap.get(CRServo.class, RobotConstants.Turret.SERVO_LEFT);
        rightServo = hardwareMap.get(CRServo.class, RobotConstants.Turret.SERVO_RIGHT);


        // Both servos must push the turret the SAME way, otherwise they fight each other.
        leftServo.setDirection(RobotConstants.Turret.SERVO_LEFT_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        rightServo.setDirection(RobotConstants.Turret.SERVO_RIGHT_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);


        // The encoder cable is in the encoder socket of an existing motor port, so the SDK
        // exposes the count through that motor. Read-only: no setMode, setPower or
        // setDirection here, or the real motor on that port would be disturbed.
        turretEncoder = hardwareMap.get(DcMotorEx.class, RobotConstants.Turret.ENCODER_PORT);
        resetAngle();
        ticksAtConstruction = lastEncoderTicks;


        pidfController = new PIDFController(
                RobotConstants.Turret.KI,
                RobotConstants.Turret.KD,
                RobotConstants.Turret.KF
        );
        targetVelTimer.reset();
    }


    /**
     * Declares the turret's current position to be 0 rad (pointing forward).
     * Call only when it really is. Stores an offset instead of resetting the
     * hub encoder, so this is safe to call at any time.
     */
    public void resetAngle() {
        zeroOffsetTicks = readRawTicks();
        lastEncoderTicks = zeroOffsetTicks;
        currentAngleRad = 0.0;
        // The aimed state belongs to the old zero: let the next update() decide it again.
        onTarget = false;
        restartMonitor();
    }


    /** @return encoder counts the turret has moved from its zero (unsigned by ENCODER_REVERSED) */
    public int getTicksSinceZero() {
        return lastEncoderTicks - zeroOffsetTicks;
    }


    private int getSignedTicksSinceZero() {
        int ticks = lastEncoderTicks - zeroOffsetTicks;
        return RobotConstants.Turret.ENCODER_REVERSED ? -ticks : ticks;
    }


    /**
     * @return true once the encoder count has changed since this object was built. While
     *         this is false after the turret was turned (by hand or by the servos), the
     *         encoder is not being read: check {@link RobotConstants.Turret#ENCODER_PORT}.
     */
    public boolean isEncoderSeenMoving() {
        return encoderSeenMoving;
    }


    /** @return raw encoder count that currently means 0 rad (turret straight forward) */
    public int getZeroOffsetTicks() {
        return zeroOffsetTicks;
    }


    /**
     * Restores a zero saved earlier with {@link #getZeroOffsetTicks()}, instead of
     * declaring the current position to be 0. The hub keeps counting between OpModes, so
     * a saved zero stays valid as long as the hub has not lost power since.
     *
     * @param zeroTicks raw encoder count that means turret straight forward
     */
    public void restoreZero(int zeroTicks) {
        zeroOffsetTicks = zeroTicks;
        currentAngleRad = readAngleRadians();
        // The aimed state belongs to the old zero: let the next update() decide it again.
        onTarget = false;
        restartMonitor();
    }


    /**
     * Hub encoder count with the shared motor's direction setting undone. The SDK negates
     * the count when a motor is set to REVERSE; that setting belongs to the motor that
     * shares the port (the intake), so flipping the intake's direction must never flip the
     * turret angle. Read-only. (The motor TYPE chosen in the config can still flip the
     * sign; {@link RobotConstants.Turret#ENCODER_REVERSED} covers that.)
     */
    private int readRawTicks() {
        return rawTicks(turretEncoder);
    }


    private static int rawTicks(DcMotorEx encoderMotor) {
        int ticks = encoderMotor.getCurrentPosition();
        return encoderMotor.getDirection() == DcMotorSimple.Direction.REVERSE ? -ticks : ticks;
    }


    /**
     * Reads the turret encoder's raw count WITHOUT building a turret: no servo is looked up
     * and nothing is commanded. Autonomous uses this to record the count that means
     * "turret straight forward", so TeleOp can restore it with {@link #restoreZero(int)}
     * and know the turret's real angle even if it moved during autonomous.
     *
     * @return raw encoder count, in the same units as {@link #getZeroOffsetTicks()}
     */
    public static int readEncoderTicks(HardwareMap hardwareMap) {
        return rawTicks(hardwareMap.get(DcMotorEx.class, RobotConstants.Turret.ENCODER_PORT));
    }


    /**
     * Reads the encoder without commanding the servos. Call from {@code init_loop()} so
     * the angle and tick telemetry are live before Play while the servos are unpowered.
     */
    public void refresh() {
        applyLiveConfig();
        currentAngleRad = readAngleRadians();
    }


    /**
     * Picks up values edited in Panels since the last call. Runs at the start of
     * {@link #update(Pose)} and {@link #refresh()}. Only values that CHANGED are applied, so
     * the setters ({@link #setGains}, {@link #setMountingOffset}, ...) keep working until the
     * matching value is edited in Panels. Everything not handled here is read straight from
     * {@link RobotConstants.Turret} wherever it is used.
     */
    private void applyLiveConfig() {
        double ki = RobotConstants.Turret.KI;
        double kd = RobotConstants.Turret.KD;
        double kf = RobotConstants.Turret.KF;
        double kv = RobotConstants.Turret.KV;
        if (ki != appliedKi || kd != appliedKd || kf != appliedKf || kv != appliedKv) {
            pidfController.setGains(ki, kd, kf);
            this.kV = kv;
            appliedKi = ki;
            appliedKd = kd;
            appliedKf = kf;
            appliedKv = kv;
        }


        double offsetX = RobotConstants.Turret.OFFSET_X_INCHES;
        double offsetY = RobotConstants.Turret.OFFSET_Y_INCHES;
        if (offsetX != appliedOffsetX || offsetY != appliedOffsetY) {
            setMountingOffset(offsetX, offsetY);
            appliedOffsetX = offsetX;
            appliedOffsetY = offsetY;
        }


        boolean limits = RobotConstants.Turret.USE_SOFT_LIMITS;
        double minDeg = RobotConstants.Turret.MIN_ANGLE_DEGREES;
        double maxDeg = RobotConstants.Turret.MAX_ANGLE_DEGREES;
        if (limits != appliedUseSoftLimits || minDeg != appliedMinAngleDeg
                || maxDeg != appliedMaxAngleDeg) {
            setSoftLimitsDegrees(limits, minDeg, maxDeg);
            appliedUseSoftLimits = limits;
            appliedMinAngleDeg = minDeg;
            appliedMaxAngleDeg = maxDeg;
        }


        double homeDeg = RobotConstants.Turret.HOME_ANGLE_DEGREES;
        if (homeDeg != appliedHomeAngleDeg) {
            setHomeAngle(Math.toRadians(homeDeg));
            appliedHomeAngleDeg = homeDeg;
        }


        double encoderRatio = RobotConstants.Turret.ENCODER_TO_TURRET_RATIO;
        if (encoderRatio != appliedEncoderRatio) {
            appliedEncoderRatio = encoderRatio;
            // The measured angle jumps with the new ratio: that is not the turret moving.
            currentAngleRad = readAngleRadians();
            restartMonitor();
        }


        boolean leftReversed = RobotConstants.Turret.SERVO_LEFT_REVERSED;
        boolean rightReversed = RobotConstants.Turret.SERVO_RIGHT_REVERSED;
        boolean encoderReversed = RobotConstants.Turret.ENCODER_REVERSED;
        if (leftReversed != appliedLeftReversed || rightReversed != appliedRightReversed
                || encoderReversed != appliedEncoderReversed) {
            if (leftReversed != appliedLeftReversed) {
                leftServo.setDirection(leftReversed
                        ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            }
            if (rightReversed != appliedRightReversed) {
                rightServo.setDirection(rightReversed
                        ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            }
            appliedLeftReversed = leftReversed;
            appliedRightReversed = rightReversed;
            appliedEncoderReversed = encoderReversed;


            // A direction flag was edited, so forget the run-time servo flip that was made to
            // compensate for the OLD flags (otherwise the fix and the flip cancel out), and
            // clear a stop that came from the directions disagreeing. Re-read the angle first:
            // ENCODER_REVERSED changes its sign, and the monitor must start from the new one.
            servoSign = 1;
            autoFlipCount = 0;
            jogDirectionMismatch = false;
            if (directionFault) {
                encoderFault = false;
                directionFault = false;
            }
            pidfController.reset();
            currentAngleRad = readAngleRadians();
            restartMonitor();
        }
    }


    /**
     * Reads the encoder and converts its zero-relative count to a chassis-relative
     * angle using the tracking encoder calibration. The result is continuous (it
     * keeps counting past +/- PI), which is what the soft limits need.
     */
    private double readAngleRadians() {
        int rawTicks = readRawTicks();
        lastEncoderTicks = rawTicks;
        if (Math.abs(rawTicks - ticksAtConstruction) >= RobotConstants.Turret.ENCODER_STALL_MIN_TICKS) {
            encoderSeenMoving = true;
        }
        int ticks = getSignedTicksSinceZero();
        return Math.toRadians(ticks / encoderTicksPerDegree());
    }


    /**
     * Call once per loop. Computes the chassis-relative angle to the target from the
     * Pedro pose and drives the servos with PIDF control on the encoder angle.
     *
     * @param currentPose current robot {@link Pose} from Pedro Pathing
     */
    public void update(Pose currentPose) {
        applyLiveConfig();
        currentAngleRad = readAngleRadians();
        robotHeadingRad = currentPose.heading();
        monitorTurret();


        if (!enabled || mode == TurretMode.DISABLED) {
            stop();
            return;
        }


        // MANUAL comes before the fault check on purpose: the jog is open-loop, so it is
        // the operator's way to move the turret when the encoder is not working.
        if (mode == TurretMode.MANUAL) {
            onTarget = false;
            // Nothing is being aimed at while jogging, so the "target" angles shown on the
            // Driver Station follow where the turret points now (robot angle and field angle).
            relativeTargetAngleRad = AngleUnit.normalizeRadians(currentAngleRad);
            targetGlobalAngleRad = AngleUnit.normalizeRadians(currentAngleRad + robotHeadingRad);
            double power = manualPower;
            if (useSoftLimits) {
                if ((currentAngleRad >= maxAngleRadians && power > 0.0)
                        || (currentAngleRad <= minAngleRadians && power < 0.0)) {
                    power = 0.0;
                }
            }
            setServoPower(Range.clip(power, -RobotConstants.Turret.MAX_POWER,
                    RobotConstants.Turret.MAX_POWER));
            return;
        }


        // HOME and TRACKING aim with the measured angle. Without a working measurement
        // they would only spin the turret, so they stay stopped until the fault is cleared.
        if (encoderFault) {
            stop();
            return;
        }


        if (mode == TurretMode.HOME) {
            driveToRelativeAngle(homeAngleRad);
            return;
        }


        if (currentPose == null) {
            stop();
            return;
        }


        selectTargetSide(currentPose);


        // 1. Robot frame -> world frame (turret pivot position)
        double robotX = currentPose.x();
        double robotY = currentPose.y();
        double robotHeading = currentPose.heading();


        double cosH = Math.cos(robotHeading);
        double sinH = Math.sin(robotHeading);


        double turretWorldX = robotX + (xOffsetInches * cosH - yOffsetInches * sinH);
        double turretWorldY = robotY + (xOffsetInches * sinH + yOffsetInches * cosH);


        // 2. Global angle to hive -> chassis-relative angle in [-PI, PI]
        targetGlobalAngleRad = Math.atan2(targetYInches - turretWorldY, targetXInches - turretWorldX);
        double relativeTargetAngle = AngleUnit.normalizeRadians(targetGlobalAngleRad - robotHeading);


        // 3. Apply the angles tuned on the field (see TurretAngleTable). Its points belong to
        // the two hive sides, so they do not apply to a manually set target.
        boolean tuning = TurretAngleTable.isTuning();
        double tuningAngleDeg = TurretAngleTable.TUNING_ANGLE_DEG;
        if (tuning != wasTuning || (tuning && tuningAngleDeg != previousTuningAngleDeg)) {
            // The target is about to jump: do not read the jump as target velocity.
            firstTargetSample = true;
            onTarget = false;
        }
        wasTuning = tuning;
        previousTuningAngleDeg = tuningAngleDeg;
        if (tuning) {
            relativeTargetAngle = AngleUnit.normalizeRadians(Math.toRadians(tuningAngleDeg));
        } else if (autoSelectSide) {
            relativeTargetAngle = Double.isNaN(spotCorrectionDeg)
                    ? TurretAngleTable.aimAngle(relativeTargetAngle, currentPose, aimingAtTopSide)
                    : AngleUnit.normalizeRadians(
                            relativeTargetAngle + Math.toRadians(spotCorrectionDeg));
        }


        driveToRelativeAngle(relativeTargetAngle);
    }


    private void driveToRelativeAngle(double relativeTargetAngle) {
        // A deliberate target jump (new target, mode, zero, ...) also restarts the held target.
        boolean targetJumped = firstTargetSample;
        targetClipped = false;
        if (useSoftLimits) {
            double clipped = Range.clip(relativeTargetAngle, minAngleRadians, maxAngleRadians);
            targetClipped = Math.abs(clipped - relativeTargetAngle) > 1e-9;
            relativeTargetAngle = clipped;
        }
        relativeTargetAngleRad = relativeTargetAngle;


        // Target angular velocity (rad/s) for kV feedforward. It is capped at the turret's
        // top speed and low-pass filtered, so one jittery loop time cannot spike the
        // feedforward. A deliberate target jump (side switch, new target, new home angle)
        // sets firstTargetSample so the jump is not mistaken for a fast-moving target.
        double dt = targetVelTimer.seconds();
        targetVelTimer.reset();
        double maxVelocity = RobotConstants.Turret.RAD_PER_SEC_AT_FULL_POWER;
        if (!firstTargetSample && dt > 1e-4 && dt <= 0.5) {
            double rawVelocity = Range.clip(
                    AngleUnit.normalizeRadians(relativeTargetAngleRad - previousTargetAngleRad) / dt,
                    -maxVelocity, maxVelocity);
            double alpha = dt / (RobotConstants.Turret.TARGET_VELOCITY_FILTER_SECONDS + dt);
            targetAngularVelocityRadSec += alpha * (rawVelocity - targetAngularVelocityRadSec);
            rawTargetVelocityRadSec = rawVelocity;
        } else {
            firstTargetSample = false;
            targetAngularVelocityRadSec = 0.0;
            rawTargetVelocityRadSec = 0.0;
        }
        previousTargetAngleRad = relativeTargetAngleRad;


        // "Target is moving" with hysteresis: on above the threshold, off again only below
        // half of it. A filtered speed that hovers around ONE threshold would otherwise flip
        // the on-target output between zero power and feedforward every few loops.
        double targetSpeed = Math.abs(targetAngularVelocityRadSec);
        double movingEnter = Math.toRadians(RobotConstants.Turret.TARGET_MOVING_THRESHOLD_DEG_SEC);
        targetMovingLatched = targetSpeed > (targetMovingLatched ? 0.5 * movingEnter : movingEnter);
        boolean targetMoving = targetMovingLatched;


        // Held target (no twitching from pose noise). While the target stands still, the
        // turret keeps aiming at the same angle until the computed target drifts more than
        // TARGET_HOLD_DEGREES from it. Pose noise of a few hundredths of a degree would
        // otherwise move the setpoint every loop, and every move can mean a correction kick
        // at the minimum power. A moving target is followed every loop as before.
        double holdRad = Math.toRadians(RobotConstants.Turret.TARGET_HOLD_DEGREES);
        if (!haveHeldTarget || targetJumped || targetMoving || !(holdRad > 0.0)
                || Math.abs(AngleUnit.normalizeRadians(relativeTargetAngleRad - heldTargetAngleRad))
                > holdRad) {
            heldTargetAngleRad = relativeTargetAngleRad;
            haveHeldTarget = true;
        }
        relativeTargetAngleRad = heldTargetAngleRad;


        // Convert the desired angle into a zero-relative encoder setpoint, then compare
        // it directly with the measured encoder count.
        double ticksPerDegree = encoderTicksPerDegree();
        double currentEncoderTicks = getSignedTicksSinceZero();
        double targetEncoderTicks = Math.round(
                Math.toDegrees(relativeTargetAngleRad) * ticksPerDegree);
        double fullTurnTicks = 360.0 * ticksPerDegree;
        double halfTurnTicks = fullTurnTicks / 2.0;
        double errorTicks = targetEncoderTicks - currentEncoderTicks;


        // Choose the shortest encoder-count path across a full revolution.
        errorTicks = (errorTicks + halfTurnTicks) % fullTurnTicks;
        if (errorTicks < 0.0) {
            errorTicks += fullTurnTicks;
        }
        errorTicks -= halfTurnTicks;


        // Don't let the shortest path cross the mechanical limits (cable wrap)
        if (useSoftLimits) {
            double unwrappedTargetTicks = currentEncoderTicks + errorTicks;
            double minLimitTicks = Math.toDegrees(minAngleRadians) * ticksPerDegree;
            double maxLimitTicks = Math.toDegrees(maxAngleRadians) * ticksPerDegree;
            if (unwrappedTargetTicks > maxLimitTicks) {
                errorTicks -= fullTurnTicks;
            } else if (unwrappedTargetTicks < minLimitTicks) {
                errorTicks += fullTurnTicks;
            }
        }
        angleErrorRad = Math.toRadians(errorTicks / ticksPerDegree);


        // Aimed, with hysteresis. The turret becomes aimed inside the (tight) tolerance and
        // stays aimed until the error grows beyond the (wider) exit tolerance. Without this
        // a correction kick at the minimum power can carry the turret across the whole
        // tolerance band, and the kick back does the same in the other direction: jitter.
        // The wider exit band is used only while the target is NOT moving; a moving target
        // keeps the tight tolerance so tracking does not get looser while the chassis turns.
        // onTarget still holds last loop's value here; every place that must forget it
        // (mode change, new target, stop, new zero) sets it to false.
        double absErrorTicks = Math.abs(errorTicks);
        double enterTolerance = Math.toRadians(RobotConstants.Turret.ANGLE_TOLERANCE_DEGREES);
        double exitTolerance = Math.max(
                Math.toRadians(RobotConstants.Turret.ANGLE_EXIT_TOLERANCE_DEGREES),
                enterTolerance);
        double enterToleranceTicks = Math.toDegrees(enterTolerance) * ticksPerDegree;
        double exitToleranceTicks = Math.toDegrees(exitTolerance) * ticksPerDegree;
        onTarget = absErrorTicks <= enterToleranceTicks
                || (onTarget && !targetMoving && absErrorTicks <= exitToleranceTicks);


        double power;
        if (onTarget) {
            // Aimed. The PID is idle here: restart its timing but keep the integral, so a
            // slowly moving target does not restart the controller from zero every time
            // the turret catches up.
            pidfController.resetTiming();
            if (targetMoving) {
                // The target is still sweeping (chassis turning or driving past the hive).
                // Keep pace with feedforward instead of stopping dead, otherwise the
                // turret stops, falls behind, jumps and stops again.
                power = pidfController.feedforward(targetAngularVelocityRadSec, kV);
            } else {
                power = 0.0;
            }
        } else if (willCoastIntoTolerance(enterTolerance)) {
            // Stop early (no overshoot). The turret is already moving fast enough to coast
            // into the tolerance band, or past the target, before the next loop can react.
            // Cutting the power now lets it glide in; keeping it on would carry it through
            // the band, and the kick back the other way is the back-and-forth jitter.
            pidfController.resetTiming();
            power = targetMoving ? pidfController.feedforward(targetAngularVelocityRadSec, kV) : 0.0;
        } else {
            // Main term: the turning speed profile (flat out far away, then slow down).
            power = pidfController.calculate(angleErrorRad, approachPower(angleErrorRad),
                    targetAngularVelocityRadSec, kV);


            // Never leave the turret outside tolerance with a correction too weak to move
            // it. Only a WEAK command (below the minimum power) is touched here.
            double minPower = RobotConstants.Turret.MIN_COMMAND_POWER;
            if (Math.abs(power) < minPower) {
                double errorSign = Math.signum(angleErrorRad);
                if (!targetMoving) {
                    // Target standing still: always push toward it with the minimum power.
                    power = errorSign * minPower;
                } else if (Math.signum(power) == errorSign) {
                    // Target moving and the controller wants a weak push toward it.
                    double velocitySign = Math.signum(targetAngularVelocityRadSec);
                    boolean targetComingToTurret = velocitySign != errorSign
                            && Math.signum(rawTargetVelocityRadSec) == velocitySign
                            && Math.abs(rawTargetVelocityRadSec)
                            > 0.5 * movingEnter;
                    // Turret AHEAD of a target that is still travelling toward it: wait for
                    // the target instead of kicking the turret backwards (that makes it
                    // chatter). Turret BEHIND the target: push with the minimum power.
                    power = targetComingToTurret ? 0.0 : errorSign * minPower;
                }
                // else: moving target and the controller asks for the other direction
                // (velocity feedforward). Leave that command alone.
            }
        }


        // Shot being fed: the turret stays completely still (no corrections, no feedforward)
        // so it cannot move while the balls leave. The aim and error above are still
        // worked out, for telemetry and so aiming resumes at once when the shot ends.
        if (shotFreeze && RobotConstants.Turret.FREEZE_DURING_SHOT) {
            pidfController.resetTiming();
            power = 0.0;
        }


        // Hard cutoff if already at/beyond a soft limit and still pushing outward
        if (useSoftLimits) {
            if ((currentAngleRad >= maxAngleRadians && power > 0.0)
                    || (currentAngleRad <= minAngleRadians && power < 0.0)) {
                power = 0.0;
            }
        }


        double maxPower = RobotConstants.Turret.MAX_POWER;
        setServoPower(Range.clip(power, -maxPower, maxPower));
    }


    /**
     * @return true if, at the speed the encoder measures now, the turret will be inside the
     *         tolerance band (or past the target) within
     *         {@link RobotConstants.Turret#STOP_LOOKAHEAD_SECONDS}, so the power should be cut
     *         now. Always false while the turret is not moving toward the target, so a turret
     *         at rest (or a dead encoder, which reads no speed) still gets its push.
     */
    private boolean willCoastIntoTolerance(double enterToleranceRad) {
        double lookahead = RobotConstants.Turret.STOP_LOOKAHEAD_SECONDS;
        if (!(lookahead > 0.0)) {
            return false;
        }
        // The error shrinks at (turret speed - target speed) when the turret moves toward it.
        double closingSpeed = (measuredVelocityRadSec - targetAngularVelocityRadSec)
                * Math.signum(angleErrorRad);
        if (closingSpeed <= 0.0) {
            return false;
        }
        double predictedRemaining = Math.abs(angleErrorRad) - closingSpeed * lookahead;
        return predictedRemaining <= enterToleranceRad;
    }


    /**
     * Turning speed profile: the servo power for a given distance from the target.
     *
     * <ul>
     *   <li>Farther than {@link RobotConstants.Turret#SLOWDOWN_START_DEGREES}: full
     *       {@link RobotConstants.Turret#MAX_POWER}, so big moves are as fast as possible.</li>
     *   <li>Closer than that: the power drops by
     *       {@link RobotConstants.Turret#SLOWDOWN_POWER_PER_DEGREE} for every degree closer
     *       to the target, so the turret brakes before it arrives.</li>
     *   <li>It never drops below {@link RobotConstants.Turret#MIN_COMMAND_POWER}, the
     *       smallest power the code uses to correct toward the target (the servo dead
     *       zone plus a margin).</li>
     *   <li>Safety rule: the slow-down is never gentler than what it takes to reach that
     *       minimum power by the time the turret arrives. A ramp that arrives hotter makes
     *       the turret swing back and forth across the target without stopping, so a
     *       rate that is too small for the chosen zone and MAX_POWER is steepened here.</li>
     * </ul>
     *
     * @param angleErrorRad signed angle error, radians (target minus measured)
     * @return signed servo power pointing toward the target
     */
    private static double approachPower(double angleErrorRad) {
        double maxPower = RobotConstants.Turret.MAX_POWER;
        // Guard against MAX_POWER being set below the minimum during first tests.
        double minPower = Math.min(RobotConstants.Turret.MIN_COMMAND_POWER, maxPower);


        double startDeg = RobotConstants.Turret.SLOWDOWN_START_DEGREES;
        double rate = RobotConstants.Turret.SLOWDOWN_POWER_PER_DEGREE;
        if (startDeg > 0.0) {
            // A ramp too gentle for this zone and MAX_POWER would arrive above the minimum
            // power and swing across the target forever. Steepen it so the power always
            // gets down to the minimum by the time the turret reaches the target.
            rate = Math.max(rate, (maxPower - minPower) / startDeg);
        }


        double distanceDeg = Math.toDegrees(Math.abs(angleErrorRad));
        double degreesIntoSlowZone = startDeg - distanceDeg;


        double power = maxPower;
        if (degreesIntoSlowZone > 0.0) {
            power = maxPower - rate * degreesIntoSlowZone;
        }
        return Math.signum(angleErrorRad) * Range.clip(power, minPower, maxPower);
    }


    /**
     * Sends the same power to both servos. {@code power} is in turret terms (+ =
     * counterclockwise); the runtime {@link #servoSign} correction is applied here.
     */
    private void setServoPower(double power) {
        lastCommandedPower = power;
        leftServo.setPower(power * servoSign);
        rightServo.setPower(power * servoSign);
    }


    /**
     * Safety net for the feedback loop. Runs every {@link #update(Pose)}, before the
     * servos are commanded, and compares the measured angle with the power commanded on
     * the previous loop. See {@link #monitorStall} and {@link #monitorDirection}.
     */
    private void monitorTurret() {
        double dt = monitorLoopTimer.seconds();
        monitorLoopTimer.reset();
        double velocityRadSec = (dt > 1e-4 && dt <= 0.5)
                ? (currentAngleRad - previousMonitorAngleRad) / dt : 0.0;
        previousMonitorAngleRad = currentAngleRad;
        measuredVelocityRadSec = velocityRadSec;


        boolean closedLoop = mode == TurretMode.HOME || mode == TurretMode.TRACKING;
        monitorStall(lastCommandedPower, closedLoop);
        monitorDirection(lastCommandedPower, velocityRadSec, closedLoop);
    }


    /**
     * Encoder not counting. While HOME or TRACKING commands any power meant to move the
     * turret ({@link RobotConstants.Turret#MIN_COMMAND_POWER} or more) in one direction,
     * the count must keep changing. If it moves by less than
     * {@link RobotConstants.Turret#ENCODER_STALL_MIN_TICKS} for
     * {@link RobotConstants.Turret#ENCODER_STALL_SECONDS} (strong command) or
     * {@link RobotConstants.Turret#ENCODER_STALL_SLOW_SECONDS} (weak command), the turret
     * is not being measured or cannot move: latch {@link #encoderFault}.
     *
     * <p>This has to cover the WEAK commands too. With a count that never changes and the
     * robot roughly facing the hive, the error is a constant degree or two and the command
     * is the constant minimum power: the turret turns slow circles forever. Only a check
     * that works at the minimum power can catch that.
     *
     * <p>MANUAL is not checked: the jog is open-loop and must keep working without the
     * encoder.
     */
    private void monitorStall(double power, boolean closedLoop) {
        double minPower = Math.min(RobotConstants.Turret.MIN_COMMAND_POWER,
                RobotConstants.Turret.MAX_POWER) - 1e-6;
        double sign = (closedLoop && Math.abs(power) >= minPower) ? Math.signum(power) : 0.0;
        boolean progress = Math.abs(lastEncoderTicks - stallStartTicks)
                >= RobotConstants.Turret.ENCODER_STALL_MIN_TICKS;
        if (sign == 0.0 || sign != stallPowerSign || progress) {
            // Not driving, direction changed, or the count moved: start a fresh window.
            stallPowerSign = sign;
            stallStartTicks = lastEncoderTicks;
            stallTimer.reset();
            return;
        }
        double limitSeconds = Math.abs(power) >= RobotConstants.Turret.ENCODER_STALL_MIN_POWER
                ? RobotConstants.Turret.ENCODER_STALL_SECONDS
                : RobotConstants.Turret.ENCODER_STALL_SLOW_SECONDS;
        if (stallTimer.seconds() >= limitSeconds) {
            encoderFault = true;
            directionFault = false;
            restartMonitor();
        }
    }


    /**
     * Servo and encoder directions disagree. A command at or above
     * {@link RobotConstants.Turret#DIRECTION_MONITOR_MIN_POWER} must move the measured
     * angle THAT way. If the angle instead travels the other way by
     * {@link RobotConstants.Turret#RUNAWAY_DEGREES} plus the coast allowance, the loop is
     * running backwards (every correction pushes the turret further from the target).
     *
     * <ul>
     *   <li>HOME / TRACKING: flip the runtime servo sign so the loop is stable again and
     *       report it. After {@link RobotConstants.Turret#MAX_AUTO_FLIPS} flips, stop the
     *       turret instead: flipping is not fixing it.</li>
     *   <li>MANUAL: only report it. Reversing the servos in the middle of a jog would turn
     *       the turret the other way under the operator's thumb.</li>
     * </ul>
     *
     * <p>Coast allowance: when the command reverses while the turret is still moving (it
     * overshot the target after a fast move), the turret keeps going the "wrong" way for
     * a moment. That is not a reversed servo. The allowed wrong-way travel is therefore
     * raised by the turret's speed at that moment times
     * {@link RobotConstants.Turret#DIRECTION_MONITOR_COAST_SECONDS}.
     */
    private void monitorDirection(double power, double velocityRadSec, boolean closedLoop) {
        double runawayRad = Math.toRadians(RobotConstants.Turret.RUNAWAY_DEGREES);
        double sign = Math.abs(power) >= RobotConstants.Turret.DIRECTION_MONITOR_MIN_POWER
                ? Math.signum(power) : 0.0;
        if (sign == 0.0 || sign != directionPowerSign) {
            // New command direction (or no real command): start a window from here.
            boolean reversed = sign != 0.0 && directionPowerSign == -sign;
            if (closedLoop && reversed && Math.abs(angleErrorRad) > Math.PI / 2.0
                    && commandReversedFarFromTarget()) {
                directionPowerSign = 0.0;
                directionsDisagree();
                return;
            }
            directionPowerSign = sign;
            directionStartAngleRad = currentAngleRad;
            double speedAgainstCommand = Math.max(0.0, -sign * velocityRadSec);
            directionAllowedRad = runawayRad
                    + speedAgainstCommand * RobotConstants.Turret.DIRECTION_MONITOR_COAST_SECONDS;
            return;
        }


        double movedRad = sign * (currentAngleRad - directionStartAngleRad); // + = the commanded way
        if (movedRad >= runawayRad) {
            // Moving the right way. Start a fresh window from here, with no coast allowance.
            directionStartAngleRad = currentAngleRad;
            directionAllowedRad = runawayRad;
        } else if (movedRad <= -directionAllowedRad) {
            // Pushed one way, went the other way.
            directionPowerSign = 0.0; // the next loop opens a new window at the current speed
            if (closedLoop) {
                directionsDisagree();
            } else {
                jogDirectionMismatch = true;
            }
        }
    }


    /**
     * Counts command reversals that happen more than 90 degrees from the target (see
     * {@link RobotConstants.Turret#ANTIPODE_CHATTER_REVERSALS}).
     *
     * @return true once there were enough of them, close enough together, to mean the
     *         turret is buzzing at the point opposite the target
     */
    private boolean commandReversedFarFromTarget() {
        if (farReversalCount == 0
                || farReversalTimer.seconds() > RobotConstants.Turret.ANTIPODE_CHATTER_SECONDS) {
            farReversalCount = 0;
            farReversalTimer.reset();
        }
        farReversalCount++;
        if (farReversalCount >= RobotConstants.Turret.ANTIPODE_CHATTER_REVERSALS) {
            farReversalCount = 0;
            return true;
        }
        return false;
    }


    /**
     * HOME / TRACKING found the servo and encoder directions disagreeing: flip the
     * runtime servo sign, or stop the turret if that was already tried
     * {@link RobotConstants.Turret#MAX_AUTO_FLIPS} times.
     */
    private void directionsDisagree() {
        if (autoFlipCount >= RobotConstants.Turret.MAX_AUTO_FLIPS) {
            encoderFault = true;
            directionFault = true;
        } else {
            servoSign = -servoSign;
            autoFlipCount++;
            pidfController.reset();
        }
    }


    /** Forgets both monitor windows. Called when the zero, the mode or the fault changes. */
    private void restartMonitor() {
        directionPowerSign = 0.0;
        directionStartAngleRad = currentAngleRad;
        directionAllowedRad = Math.toRadians(RobotConstants.Turret.RUNAWAY_DEGREES);
        farReversalCount = 0;
        stallPowerSign = 0.0;
        stallStartTicks = lastEncoderTicks;
        stallTimer.reset();
        previousMonitorAngleRad = currentAngleRad;
        monitorLoopTimer.reset();
    }


    /**
     * Operator jog. Switches to {@link TurretMode#MANUAL} and drives the servos with a
     * fixed power. Call it every loop a jog button is held, and call {@code jog(0.0)}
     * when it is released: the turret then stops and stays where it is, still in MANUAL,
     * until another mode is selected. Open-loop, so it works without the encoder.
     *
     * @param power servo power, + = counterclockwise (left from above), 0 = stop
     */
    public void jog(double power) {
        if (mode != TurretMode.MANUAL) {
            setMode(TurretMode.MANUAL);
        }
        manualPower = power;
    }


    /**
     * @return true if HOME and TRACKING are stopped because the monitor saw the encoder
     *         not counting, or the direction flipping over and over (see
     *         {@link #clearFault()}). MANUAL jog still works.
     */
    public boolean hasEncoderFault() {
        return encoderFault;
    }


    /** Clears {@link #hasEncoderFault()} so HOME and TRACKING drive the turret again. */
    public void clearFault() {
        encoderFault = false;
        directionFault = false;
        restartMonitor();
    }


    /** @return how many times the servo direction was flipped at run time (0 = flags are right) */
    public int getAutoFlipCount() {
        return autoFlipCount;
    }


    /** @return true if the servos are currently driven opposite to the RobotConstants flags */
    public boolean isServoDirectionAutoFlipped() {
        return servoSign < 0;
    }


    /**
     * Manually sets the target coordinate (Pedro inches). This turns OFF automatic hive-side
     * selection; call {@link #setAutoSelectSide(boolean)} with true to turn it back on.
     */
    public void setTargetCoordinate(double x, double y) {
        if (autoSelectSide || x != targetXInches || y != targetYInches) {
            // The target is about to jump: do not read the jump as target velocity,
            // and the turret is not aimed at the NEW target until update() says so.
            firstTargetSample = true;
            onTarget = false;
        }
        this.autoSelectSide = false;
        this.targetXInches = x;
        this.targetYInches = y;
    }


    /**
     * Picks the upper or lower hive side from the robot's Y position.
     *
     * <p>The first time (and after automatic selection is switched back on) the side is
     * chosen by which half of the field the robot is in. After that a small hysteresis
     * band around the midline stops the target from flipping back and forth when the
     * robot is driving along the line.
     */
    private void selectTargetSide(Pose pose) {
        if (!autoSelectSide || pose == null) {
            return;
        }
        double y = pose.y();
        double mid = RobotConstants.Turret.SIDE_SWITCH_Y_INCHES;
        double band = RobotConstants.Turret.SIDE_HYSTERESIS_INCHES;


        boolean top = aimingAtTopSide;
        if (!sideChosen) {
            top = y >= mid;
        } else if (y > mid + band) {
            top = true;
        } else if (y < mid - band) {
            top = false;
        }


        if (sideChosen && top != aimingAtTopSide) {
            // Side switch: the target jumps. Do not read the jump as target velocity.
            firstTargetSample = true;
        }
        aimingAtTopSide = top;
        sideChosen = true;


        targetXInches = aimingAtTopSide
                ? RobotConstants.Turret.TOP_TARGET_X_INCHES : RobotConstants.Turret.BOTTOM_TARGET_X_INCHES;
        targetYInches = aimingAtTopSide
                ? RobotConstants.Turret.TOP_TARGET_Y_INCHES : RobotConstants.Turret.BOTTOM_TARGET_Y_INCHES;
    }


    /** Turns automatic upper/lower hive side selection on or off. */
    public void setAutoSelectSide(boolean autoSelectSide) {
        if (autoSelectSide && !this.autoSelectSide) {
            // Coming back from a fixed target: pick the side fresh from the robot's
            // position, and do not read the jump back to the hive as target velocity.
            sideChosen = false;
            firstTargetSample = true;
            onTarget = false;
        }
        this.autoSelectSide = autoSelectSide;
    }


    /**
     * Makes TRACKING use one fixed correction (degrees) on top of the calculated angle to the
     * hive, in place of the {@link TurretAngleTable} blend. Main TeleOp sets it while the
     * robot is near a shot spot, with that spot's own correction. NaN goes back to the table.
     * Safe to call every loop: nothing happens while the value stays the same.
     */
    public void setSpotCorrectionDegrees(double degrees) {
        boolean same = Double.isNaN(degrees)
                ? Double.isNaN(spotCorrectionDeg) : degrees == spotCorrectionDeg;
        if (same) {
            return;
        }
        spotCorrectionDeg = degrees;
        // The target is about to jump: do not read the jump as target velocity.
        firstTargetSample = true;
        onTarget = false;
    }


    /** @return true if hive side selection is automatic (false while a fixed target is set) */
    public boolean isAutoSelectSide() {
        return autoSelectSide;
    }


    /** @return true if the turret is currently aiming at the upper hive side */
    public boolean isAimingAtTopSide() {
        return aimingAtTopSide;
    }


    public double getTargetX() {
        return targetXInches;
    }


    public double getTargetY() {
        return targetYInches;
    }


    /**
     * Turns the turret to {@link RobotConstants.Turret#START_ANGLE_DEGREES} and holds it
     * there (HOME mode) until {@link #releaseStartAngle()} or any other {@link #setMode}
     * call. Does nothing while {@link RobotConstants.Turret#HOLD_START_ANGLE} is false.
     * Call once at Play.
     */
    public void holdStartAngle() {
        if (!RobotConstants.Turret.HOLD_START_ANGLE) {
            return;
        }
        setHomeAngle(Math.toRadians(RobotConstants.Turret.START_ANGLE_DEGREES));
        setMode(TurretMode.HOME);
        holdingStartAngle = true;
    }


    /**
     * Ends the hold from {@link #holdStartAngle()}: the held angle goes back to
     * {@link RobotConstants.Turret#HOME_ANGLE_DEGREES} and the turret starts tracking the
     * hive. Does nothing if the hold is not active (so it is safe to call before every shot).
     */
    public void releaseStartAngle() {
        if (holdingStartAngle) {
            setHomeAngle(Math.toRadians(RobotConstants.Turret.HOME_ANGLE_DEGREES));
            setMode(TurretMode.TRACKING);
        }
    }


    /**
     * Locks the turret where it points right now: the current measured angle becomes the
     * HOME angle and the turret holds it with the encoder PIDF, pushing back if it is
     * knocked. Unlike {@link TurretMode#DISABLED} (zero power, free to drift), it stays put.
     * Ends with {@link #setMode} (for example TRACKING). Uses the angle from the last
     * {@link #update(Pose)} or {@link #refresh()}; if the encoder has a fault the turret
     * stops instead, like any HOME hold.
     */
    public void lockInPlace() {
        setHomeAngle(currentAngleRad);
        setMode(TurretMode.HOME);
    }


    public void setMode(TurretMode mode) {
        // Any other mode request (Dpad buttons, align, ...) ends the start hold.
        holdingStartAngle = false;
        if (this.mode != mode) {
            pidfController.reset();
            firstTargetSample = true;
            onTarget = false;
            restartMonitor();
            if (mode == TurretMode.TRACKING) {
                // Entering TRACKING: pick the hive side fresh from where the robot is now.
                // The side is not updated while HOME or MANUAL is active, so the old pick
                // (and its hysteresis) may belong to the other half of the field.
                sideChosen = false;
            }
        }
        if (mode != TurretMode.MANUAL) {
            manualPower = 0.0;
        }
        this.mode = mode;
        if (mode == TurretMode.DISABLED) {
            stop();
        }
    }


    /**
     * Sets the chassis-relative angle the turret holds in {@link TurretMode#HOME}
     * (0 = straight forward, positive = counterclockwise / left).
     *
     * @param angleRadians angle to hold, in radians
     */
    public void setHomeAngle(double angleRadians) {
        if (angleRadians != homeAngleRad) {
            // The held angle is about to jump: do not read the jump as target velocity.
            firstTargetSample = true;
            onTarget = false;
        }
        this.homeAngleRad = angleRadians;
    }


    public TurretMode getMode() {
        return mode;
    }


    /** @return the chassis-relative angle (radians) held in {@link TurretMode#HOME} */
    public double getHomeAngleRadians() {
        return homeAngleRad;
    }


    /**
     * Distance in inches from the turret pivot to the current target. Pure getter: it
     * does not change which hive side is selected.
     */
    public double getDistanceToTarget(Pose currentPose) {
        if (currentPose == null) {
            return 0.0;
        }
        double heading = currentPose.heading();
        double cosH = Math.cos(heading);
        double sinH = Math.sin(heading);


        double turretWorldX = currentPose.x() + (xOffsetInches * cosH - yOffsetInches * sinH);
        double turretWorldY = currentPose.y() + (xOffsetInches * sinH + yOffsetInches * cosH);


        return Math.hypot(targetXInches - turretWorldX, targetYInches - turretWorldY);
    }


    /** Changes the extra controller terms at run time (the slow-down profile is in RobotConstants). */
    public void setGains(double kI, double kD, double kV, double kF) {
        this.kV = kV;
        this.pidfController.setGains(kI, kD, kF);
    }


    public void setSoftLimitsDegrees(boolean useSoftLimits, double minDegrees, double maxDegrees) {
        this.useSoftLimits = useSoftLimits;
        this.minAngleRadians = Math.toRadians(minDegrees);
        this.maxAngleRadians = Math.toRadians(maxDegrees);
    }


    public void setMountingOffset(double xOffsetInches, double yOffsetInches) {
        this.xOffsetInches = xOffsetInches;
        this.yOffsetInches = yOffsetInches;
    }


    public void setEnabled(boolean enabled) {
        this.enabled = enabled;
        if (!enabled) {
            stop();
        }
    }


    /** Stops both servos and resets PIDF state. The turret is no longer "on target". */
    public void stop() {
        pidfController.reset();
        firstTargetSample = true;
        onTarget = false;
        targetMovingLatched = false;
        setServoPower(0.0);
    }


    /**
     * @return measured chassis-relative turret angle (radians, continuous, + = counterclockwise)
     *         as of the last {@link #update(Pose)} or {@link #refresh()}
     */
    public double getCurrentAngleRadians() {
        return currentAngleRad;
    }


    public double getCurrentAngleDegrees() {
        return Math.toDegrees(currentAngleRad);
    }


    /** @return raw encoder ticks from the last read, before the zero offset is applied */
    public int getEncoderTicks() {
        return lastEncoderTicks;
    }


    public double getTargetAngleRadians() {
        return relativeTargetAngleRad;
    }


    public double getTargetAngleDegrees() {
        return Math.toDegrees(relativeTargetAngleRad);
    }


    public double getAngleErrorRadians() {
        return angleErrorRad;
    }


    public double getAngleErrorDegrees() {
        return Math.toDegrees(angleErrorRad);
    }


    public double getLastCommandedPower() {
        return lastCommandedPower;
    }


    /**
     * @return where the turret actually points on the field (degrees, 0 to 360): the measured
     *         turret angle plus the robot heading from the last {@link #update(Pose)}. Compare
     *         it with the "Turret angle" field directions in ShooterSettings.
     */
    public double getActualGlobalDegrees() {
        double degrees = Math.toDegrees(currentAngleRad + robotHeadingRad) % 360.0;
        return degrees < 0.0 ? degrees + 360.0 : degrees;
    }


    /**
     * @return field angle (degrees) from the turret pivot to the target, as of the last
     *         {@link #update(Pose)} in TRACKING mode. This is the number that must change
     *         when the robot translates.
     */
    public double getTargetGlobalDegrees() {
        return Math.toDegrees(targetGlobalAngleRad);
    }


    /**
     * @return one-line turret state for the Driver Station: the mode, or what is keeping
     *         the servos stopped
     */
    public String getStatusText() {
        if (!enabled || mode == TurretMode.DISABLED) {
            return "DISABLED (stopped)";
        }
        if (mode == TurretMode.MANUAL) {
            return manualPower == 0.0
                    ? "MANUAL (stopped; Dpad Left/Right moves it)"
                    : String.format("MANUAL (jog power %.2f)", manualPower);
        }
        if (encoderFault) {
            return "STOPPED BY FAULT (was " + mode + ")";
        }
        return mode == TurretMode.HOME ? "HOME (fixed angle on the robot)" : "TRACKING (hive)";
    }


    /**
     * Adds the turret state, warnings and aiming diagnostics to the Driver Station. The
     * caller still calls {@code telemetry.update()}. Put this FIRST on the screen: these
     * are the lines that show why the turret is or is not aiming.
     *
     * <ul>
     *   <li>{@code Turret}: the mode, or what is keeping the servos stopped</li>
     *   <li>{@code encoder}: the motor port the count is read through, and whether the
     *       count has changed at all since Init</li>
     *   <li>{@code aiming at}: HIVE TOP / HIVE BOTTOM, FIXED POINT for a manual target,
     *       FIXED ANGLE in HOME mode, NOTHING when stopped</li>
     *   <li>{@code targetGlobalDeg}: field angle from the turret to the target</li>
     *   <li>{@code relativeTargetDeg}: that angle relative to the chassis (where the turret should point)</li>
     *   <li>{@code measuredAngleDeg}: where the encoder says the turret points</li>
     *   <li>{@code encoderTicks}: raw encoder count (use this to check ENCODER_REVERSED)</li>
     *   <li>{@code angleErrorDeg}: relative target minus measured, shortest path</li>
     *   <li>{@code aimed at target}: true only when TRACKING and aimed (see {@link #isAimedAtTarget()})</li>
     *   <li>{@code lastCommandedPower}: power sent to both servos this loop</li>
     * </ul>
     */
    public void addTelemetry(Telemetry telemetry) {
        // First line on the screen: the live angle, also while the turret is jogged by hand.
        telemetry.addData("TURRET ANGLE", "%.1f deg on robot (%s)", getCurrentAngleDegrees(), mode);
        telemetry.addData("TURRET GLOBAL ANGLE", "%.1f deg on field (turret + robot heading)",
                getActualGlobalDegrees());
        telemetry.addData("Turret", getStatusText());
        if (encoderFault && directionFault) {
            telemetry.addLine(String.format(
                    "!! TURRET STOPPED: DIRECTION KEEPS FLIPPING (%d flips). The measured angle does"
                            + " not follow the servos. Check that the encoder gear is tight and that"
                            + " motor port '%s' really carries the TURRET encoder. Dpad Left/Right"
                            + " still jogs. G2 Dpad Down or Up retries.",
                    autoFlipCount, RobotConstants.Turret.ENCODER_PORT));
        } else if (encoderFault) {
            telemetry.addLine(String.format(
                    "!! TURRET STOPPED: ENCODER NOT COUNTING. The servos were driven and the count"
                            + " read through motor port '%s' did not change. Either the turret"
                            + " encoder cable is not in THAT port's encoder socket (fix"
                            + " Turret.ENCODER_PORT; the init screen shows which port counts) or"
                            + " the turret cannot turn (jammed, or the minimum power is too weak:"
                            + " raise Turret.MIN_COMMAND_POWER). Dpad Left/Right still jogs. G2 Dpad"
                            + " Down or Up retries.",
                    RobotConstants.Turret.ENCODER_PORT));
        }
        if (autoFlipCount > 0) {
            telemetry.addLine(String.format(
                    "!! SERVO DIRECTION AUTO-FLIPPED (%d x, now %s). Servo and encoder directions"
                            + " disagree. Find the wrong flag on the INIT screen: turn the turret"
                            + " LEFT by hand. Angle goes UP = encoder is right, so set BOTH"
                            + " SERVO_*_REVERSED to %b. Angle goes DOWN = set ENCODER_REVERSED to %b"
                            + " and leave the servo flags.",
                    autoFlipCount, servoSign < 0 ? "reversed" : "as configured",
                    !RobotConstants.Turret.SERVO_LEFT_REVERSED,
                    !RobotConstants.Turret.ENCODER_REVERSED));
        }
        if (jogDirectionMismatch) {
            telemetry.addLine("!! JOG DIRECTION: a Dpad jog moved measuredAngleDeg the WRONG way"
                    + " (Left must make it go UP). Servo and encoder directions disagree; see"
                    + " ENCODER_REVERSED and SERVO_*_REVERSED in RobotConstants.");
        }
        telemetry.addData("Turret encoder", "port '%s', %s",
                RobotConstants.Turret.ENCODER_PORT,
                encoderSeenMoving ? "counting" : "count has NOT changed since Init");


        String aimingAt;
        if (!enabled || mode == TurretMode.DISABLED) {
            aimingAt = "NOTHING (stopped)";
        } else if (mode == TurretMode.MANUAL) {
            aimingAt = "NOTHING (manual)";
        } else if (encoderFault) {
            aimingAt = "NOTHING (stopped by fault)";
        } else if (mode == TurretMode.HOME) {
            aimingAt = String.format("FIXED ANGLE %.0f deg (not the hive)", Math.toDegrees(homeAngleRad));
        } else if (autoSelectSide) {
            aimingAt = aimingAtTopSide ? "HIVE TOP" : "HIVE BOTTOM";
        } else {
            aimingAt = "FIXED POINT";
        }
        telemetry.addData("Turret aiming at", aimingAt);
        telemetry.addData("Turret measuredAngleDeg", "%.1f", getCurrentAngleDegrees());
        telemetry.addData("Turret relativeTargetDeg", "%.1f", getTargetAngleDegrees());
        telemetry.addData("Turret angleErrorDeg", "%.2f (onTarget=%b)", getAngleErrorDegrees(), isOnTarget());
        telemetry.addData("Turret lastCommandedPower", "%.2f", lastCommandedPower);
        telemetry.addData("Turret encoderTicks", lastEncoderTicks);
        telemetry.addData("Turret targetGlobalDeg", "%.1f", getTargetGlobalDegrees());
        telemetry.addData("Turret aimed at target", isAimedAtTarget());
        telemetry.addData("Turret measured speed (deg/s)", "%.1f", Math.toDegrees(measuredVelocityRadSec));
        telemetry.addData("Turret shot freeze", shotFreeze && RobotConstants.Turret.FREEZE_DURING_SHOT);
    }


    /**
     * While {@code true}, HOME and TRACKING send zero power: the turret stays exactly where
     * it is. Call with {@code true} when the gate opens for a shot and {@code false} when the
     * shot ends (or is cancelled), so the turret cannot twitch while the balls leave.
     * Manual jog is not affected. Turned off by
     * {@link RobotConstants.Turret#FREEZE_DURING_SHOT}.
     */
    public void setShotFreeze(boolean freeze) {
        shotFreeze = freeze;
    }

    /** @return true while {@link #setShotFreeze(boolean)} holds the turret still */
    public boolean isShotFrozen() {
        return shotFreeze;
    }

    /**
     * @return true if the turret counts as aimed at the angle it was told to hold. It has
     *         hysteresis: it turns true once the error is inside
     *         {@link RobotConstants.Turret#ANGLE_TOLERANCE_DEGREES} and, while the target is
     *         not moving, stays true until the error exceeds
     *         {@link RobotConstants.Turret#ANGLE_EXIT_TOLERANCE_DEGREES}.
     *         In HOME mode that angle is the home angle, NOT the hive; use
     *         {@link #isAimedAtTarget()} to decide whether to shoot. False before the first
     *         update, whenever the turret is stopped, and from a target change until the
     *         next update.
     */
    public boolean isOnTarget() {
        return onTarget;
    }


    /**
     * @return true only if the turret is TRACKING the field target, {@link #isOnTarget()}
     *         is true (so, once the turret has settled on a stationary target, it is within
     *         the exit tolerance), and the aim angle did not have to be clipped to a soft
     *         limit. This is the "safe to shoot" check.
     */
    public boolean isAimedAtTarget() {
        return enabled && !encoderFault && mode == TurretMode.TRACKING && onTarget && !targetClipped;
    }
}

