package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Works out the servo power that turns the turret to an angle and keeps it there, without
 * shaking. {@link TurretSubsystem} owns the hardware; this class is only the arithmetic, so
 * it can be run and tested on a PC.
 *
 * <h3>Why the turret used to shake</h3>
 * A continuous-rotation servo does nothing below a certain power, so the old controller
 * corrected every small error with a fixed "minimum power" kick. How far one kick carries the
 * turret depends on the servos, the gears and the loop time, and nothing in the code measured
 * it. If a kick carried the turret past the far side of the tolerance band, the next kick
 * went the other way, and so on, forever. To hide that, the band was made wide, and the
 * turret then stopped anywhere inside it, up to a few degrees off.
 *
 * <h3>How this controller works</h3>
 * <ol>
 *   <li><b>On the way: speed in proportion to the distance, minus what the turret will still
 *       coast.</b> The wanted speed is a gain times (error - {@link #lagSeconds} x turret
 *       speed). The gain is set from the dead time of the loop ({@link #servoDelaySeconds}
 *       plus half the loop time, which is measured), because that dead time is what decides
 *       how hard a loop may pull before it swings past the target.</li>
 *   <li><b>The servos are measured, not guessed.</b> How much speed the servos give for a
 *       given power (their gain) is read from the turret's own moves: the power sent during
 *       a move, summed up, against how far the turret went. Until it has been measured the
 *       turret is moved more gently, because a guess that is too high makes it swing past.
 *       Friction is measured too: whatever power is missing between what was sent and what
 *       the turret's speed accounts for is friction, and that much is added while it moves,
 *       so it neither stops short nor creeps. Two plain signs correct it as well: a turret
 *       that swings across the target is given too much for friction, one that stops short
 *       under power too little.</li>
 *   <li><b>The last bit: one short push at a time.</b> Close to the target the smooth law is
 *       too weak to start a turret that stands still. Then the turret gets a short push, the
 *       code waits until the turret stands still again, and looks where it ended up. A push
 *       that moved nothing is given again a little stronger; a push that carried too far
 *       makes the next one weaker. So the push strength is LEARNED from the turret itself
 *       (separately for left and right). A push is never held until the turret is seen to
 *       move: the movement shows late, and by then the turret would be far past.</li>
 *   <li><b>There: no power at all.</b> Inside {@link #fineToleranceDeg} the servos get zero
 *       power and the turret is left alone until the error grows past
 *       {@link #holdToleranceDeg}.</li>
 *   <li><b>It can never shake for long.</b> If the turret still goes back and forth across
 *       the target (pushes that cannot be made small enough for this mechanism), the band it
 *       stops in is widened step by step until it stays, and narrowed again later when it
 *       settles cleanly. So it ends up as exact as the mechanism allows, and still.</li>
 * </ol>
 *
 * <h3>A reading that flickers</h3>
 * With the flywheels running the robot vibrates, and the angle read from the encoder then
 * jumps about by a few counts although the turret stands still. Taken at face value that
 * looks like a turret that never stands still, and like pushes that moved it when they did
 * not. So the flicker is measured (whenever the servos have had no power for a moment, the
 * turret stands and what the reading still does is flicker), and with a reading that flickers
 * the controller tells standing from moving over several loops instead of one, and takes
 * where the turret stands from the average of the last readings.
 *
 * <p>What was learned can be taken out with {@link #snapshot()} and given back with
 * {@link #restore}, so the owner can keep it for the next run.
 *
 * <p>All angles are degrees, speeds are degrees per second, time is seconds, power is servo
 * power (-1 to 1, positive turns the turret angle up).
 */
public final class TurretAimController {

    // =====================================================================================
    // Tunables. TurretSubsystem copies them from RobotConstants.Turret on every loop.
    // =====================================================================================

    /**
     * Servo power per degree per second of turret speed, on top of friction: the first guess.
     * The controller measures the real value from the turret's own moves.
     */
    public double kV = 0.92 / 501.8;
    /**
     * True once {@link #kV} holds a value that was measured on this turret. Until the
     * controller has measured it itself, it otherwise moves the turret more gently, because
     * a guess that is too high makes the turret swing past its target.
     */
    public boolean gainMeasured = false;
    /** Fastest the turret can turn, deg/s. The wanted speed is never more than this. */
    public double maxSpeed = 501.8;
    /**
     * How hard the turret is pulled toward the target: position gain = this / dead time of
     * the loop. 0.37 is the most a loop can take without swinging past; lower is gentler.
     */
    public double approachRatio = 0.35;
    /** Time from setPower() until the servos react, seconds (hub, PWM frame, servo). */
    public double servoDelaySeconds = 0.045;
    /** Time the turret takes to follow a change of power, seconds (its time constant). */
    public double lagSeconds = 0.11;
    /**
     * First guess of the power of a push that just moves the turret from rest. Used until the
     * turret's own pushes have shown what it takes. Until a weaker push has been seen to
     * fail, it is also kept down to what the measured friction of the moving turret allows
     * for (that friction divided by {@link #kineticShare}).
     */
    public double startPower = 0.08;
    /** The learned push power is kept inside these two. */
    public double minStartPower = 0.012;
    public double maxStartPower = 0.30;
    /**
     * First guess of the friction of the moving turret, as a share of {@link #startPower}
     * (a moving turret needs less than one that has to be started). Measured from then on.
     */
    public double kineticShare = 0.7;
    /** Below this speed (deg/s) the friction power is scaled down in proportion. */
    public double frictionSpeed = 2.5;
    /** Inside this error the servos get no power. */
    public double fineToleranceDeg = 0.25;
    /** Standing still on target, the turret is corrected again once the error passes this. */
    public double holdToleranceDeg = 0.5;
    /** The band is never widened beyond this, however much the turret overshoots. */
    public double maxToleranceDeg = 1.5;
    /** Seconds to wait after a push that moved nothing before the next, stronger one. */
    public double pushSettleSeconds = 0.12;
    /**
     * How much of the friction power is the servos' own dead band (power they ignore) and not
     * real friction. Only matters for measuring the servo gain: a turret that is braked by
     * the servos slows down faster than one that is only coasting against friction.
     */
    public double deadBandShare = 0.3;

    // =====================================================================================
    // Fixed numbers
    // =====================================================================================

    /** A gap between updates longer than this starts the controller afresh, s. */
    private static final double STALE_SECONDS = 0.25;
    /** A target that moves more than this in one loop was moved on purpose, not driven past. */
    private static final double JUMP_DEGREES = 25.0;
    /** How much of each new speed sample is taken into the filtered speeds. */
    private static final double SPEED_BLEND = 0.7;
    private static final double TARGET_BLEND = 0.6;
    /** The target counts as standing still once it has stayed inside this band for a while. */
    private static final double STILL_BAND_DEGREES = 0.35;
    private static final double STILL_SECONDS = 0.15;
    /** Slower than this (deg/s) the turret counts as standing still. */
    private static final double REST_SPEED = 1.5;
    /** The turret may be let go on target while it moves no faster than this, deg/s. */
    private static final double HOLD_SPEED = 5.0;
    /** Friction is measured while the turret moves between these two speeds, deg/s. */
    private static final double FRICTION_MIN_SPEED = 3.0;
    private static final double FRICTION_MAX_SPEED = 30.0;
    /** Share of each friction sample taken into the learned friction. */
    private static final double FRICTION_BLEND = 0.25;
    /** A push that moved the turret less than this did not move it. */
    private static final double MIN_MOVE_DEGREES = 0.04;
    /** Give up waiting for the turret to stand still after a push, s. */
    private static final double PUSH_MAX_WAIT_SECONDS = 0.35;
    /**
     * The push that starts the turret from far off is held until the turret moves. While it
     * does not, it gets stronger: by this share per second, plus this much power per second.
     */
    private static final double PUSH_RAMP_RATE = 2.2;
    private static final double PUSH_RAMP_ADD = 0.03;
    /** The power found by ramping is too high by about the ramp over the servo delay. */
    private static final double PUSH_RAMP_BACKOFF = 0.9;
    /**
     * No push lasts longer than this, s. Long enough for a held push that moves nothing to
     * climb from the weakest push power to the strongest.
     */
    private static final double PUSH_MAX_SECONDS = 2.5;
    /** A short push that moved nothing is given again with this much more power. */
    private static final double PUSH_MORE = 1.12;
    private static final double PUSH_MORE_ADD = 0.003;
    /** The turret must have stood still for this many loops before a push starts. */
    private static final int REST_LOOPS = 2;
    /** Pushes are used only where the smooth law asks for less than this times the push power. */
    private static final double PUSH_TAKEOVER = 1.0;
    /**
     * Errors of more than this many two-loop pushes are not pushed at: the turret is started
     * and the smooth law takes it from there.
     */
    private static final double PUSH_RANGE = 2.2;
    /** Onto a target that stands still, the smooth law adds this times the measured friction. */
    private static final double FRICTION_MARGIN = 1.06;
    /**
     * Each time the turret swings across the target once more under the smooth law, the
     * friction is taken to be only this share of what it was taken for.
     */
    private static final double SWING_FRICTION_SHARE = 0.7;
    /** Commands remembered for the turret model. */
    private static final int HISTORY = 48;
    /** The learned servo gain is kept within these shares of {@link #kV}. */
    private static final double GAIN_MIN_SHARE = 0.4;
    private static final double GAIN_MAX_SHARE = 1.6;
    /** A stretch of motion says something about the servo gain from this many degrees on. */
    private static final double GAIN_MIN_DEGREES = 5.0;
    /** A stretch of motion that goes on for longer than this is looked at in pieces, s. */
    private static final double GAIN_PIECE_SECONDS = 1.5;
    /** At least this share of the power must have gone into speed (the rest is friction). */
    private static final double GAIN_MIN_NET_SHARE = 0.35;
    /** Commands up to this share of the flat-out power count as surely not flat out. */
    private static final double FLAT_OUT_MARGIN = 0.85;
    /** A stretch tells the gain only if the turret was flat out for less than this share of it. */
    private static final double GAIN_MAX_FLAT_SHARE = 0.25;
    /** Pieces of command remembered for one stretch of motion, and for one loop. */
    private static final int STRETCH = 320;
    private static final int STEP = 8;
    /** Angle readings remembered, to tell a turret that stands from one that moves. */
    private static final int RECENT = 24;
    /** After this long without power the turret stands still, whatever the reading does, s. */
    private static final double QUIET_SECONDS = 0.3;
    /** The flicker is the spread of this many readings in a row. */
    private static final int FLICKER_READINGS = 6;
    /** More spread than this is not taken for flicker, deg. */
    private static final double FLICKER_MAX = 0.4;
    /**
     * A turret that is being driven, and whose reading has stayed within {@link #FLICKER_MAX}
     * of one place for this long, stands still, however much the reading flickers, s. This is
     * what gets the controller going while it does not know the flicker yet.
     */
    private static final double PLACE_SECONDS = 0.4;
    /** Share of a flicker sample taken into the learned flicker: of a larger one, of a smaller one. */
    private static final double FLICKER_UP = 0.25;
    private static final double FLICKER_DOWN = 0.02;
    /** The flicker is allowed for with this much to spare (it is measured from a few readings). */
    private static final double FLICKER_MARGIN = 1.25;
    /**
     * A push moved the turret if the angle changed by MIN_MOVE_DEGREES plus this share of the
     * flicker: for a single reading, and for the average of the readings of a standing turret.
     */
    private static final double MOVE_FLICKER_SHARE = 0.75;
    private static final double STEADY_FLICKER_SHARE = 0.15;
    /**
     * A push that lasted more than this many times what it was meant to (a loop took much
     * longer than usual while it was on) says nothing about how far an ordinary push carries.
     */
    private static final double LONG_PUSH = 1.5;

    private enum Phase {
        /** The smooth law drives the turret. */
        TRACK,
        /** A push is being given. */
        PUSH,
        /** Waiting for the turret to stand still after a push. */
        WAIT,
        /** On target: no power. */
        HOLD
    }

    // =====================================================================================
    // State
    // =====================================================================================

    private boolean running = false;
    private double lastTimeSec;
    private double lastAngleDeg;
    private double lastTargetDeg;
    private double loopSeconds = 0.03;
    private double lastDt = 0.03;

    private double rawSpeed;
    private double turretSpeed;
    private double targetSpeed;
    private double anchorDeg;
    private double anchorTimeSec;
    private boolean still;

    private Phase phase = Phase.TRACK;
    private int restLoops;
    private int movingLoops;
    private int outsideLoops;
    private boolean holdChecked;
    private double stuckSinceSec = Double.NaN;
    /** Following a target: since when the turret has stood still under the strongest push (NaN = it has not). */
    private double stuckAtMaxSinceSec = Double.NaN;

    // The last readings, newest last, and what they say about a turret that stands still.
    private final double[] recentTime = new double[RECENT];
    private final double[] recentAngle = new double[RECENT];
    private int recentCount;
    /** Since when the servos have had no power (NaN = they have power now). */
    private double quietSinceSec = Double.NaN;
    /** How many loops it takes to tell standing from moving (1 with a steady reading). */
    private int restSteps = 1;
    /** Turret speed over those loops, deg/s. */
    private double steadySpeed;
    /** Where the turret stands: the average of the readings over those loops, deg. */
    private double steadyAngleDeg;
    /**
     * A reading, and since when every reading has stayed within {@link #FLICKER_MAX} of it.
     * The angle is NaN when the next reading is to start this afresh: whenever the turret is
     * expected to move on (the target moved, a push was given).
     */
    private double placeAngleDeg = Double.NaN;
    private double placeSinceSec;

    // The turret model: the commands of the last moments, and the speed they would give a
    // turret without friction (as servo power).
    private final double[] historyTime = new double[HISTORY];
    private final double[] historyPower = new double[HISTORY];
    private int historyCount;
    private double drive;
    /** The command the servos acted on last, by the model's delay. */
    private double effectivePower;
    private double strongSinceSec = Double.NEGATIVE_INFINITY;
    /** The commands the servos acted on during the last loop: power and for how long. */
    private final double[] stepPower = new double[STEP];
    private final double[] stepSeconds = new double[STEP];
    private int stepCount;
    private double fullSinceSec = Double.NaN;
    private double previousRawSpeed;

    // The stretch of motion the servo gain is being read from.
    private int winDir;
    private double winStartAngleDeg;
    private double winStartSpeed;
    private final double[] winPower = new double[STRETCH];
    private final double[] winSeconds = new double[STRETCH];
    private int winCount;
    private boolean winTooLong;
    private boolean winReadEarly;
    private double winTime;

    private int pushDir;
    /** Loops of power this push gets; 0 = until the turret moves, then the smooth law. */
    private int pushLoops;
    private int pushLoopsDone;
    /** The power of a push in this sequence that moved nothing (0 = none). */
    private double pushFailedPower;
    private boolean pushMoved;
    private boolean pushRamped;
    private double pushPower;
    /** When this push reached the strongest push power (NaN = it has not). */
    private double pushAtMaxSinceSec = Double.NaN;
    private double pushStartSec;
    private double pushStartAngleDeg;
    private double pushStartErrorDeg;
    private double pushEndSec;
    private double lastPushMovedDeg;
    private boolean pushReversal;
    /** The next push is held until the turret moves: a short push of the greatest power moved nothing. */
    private boolean heldNext;
    /** The way the turret moved last: +1, -1, or 0 when not known. */
    private int lastMoveDir;

    // Learned while running. Kept across mode changes; forgotten by forgetLearning().
    private double startPowerPos = Double.NaN;
    private double startPowerNeg = Double.NaN;
    private boolean startPosMeasured;
    private boolean startNegMeasured;
    /**
     * True once something has shown that a weaker push than the learned one is not enough.
     * Until then the push power is also kept down to what the measured friction allows for.
     */
    private boolean startPosConfirmed;
    private boolean startNegConfirmed;
    /** The strongest push that was seen to move nothing, per direction (0 = none). */
    private double failedPowerPos;
    private double failedPowerNeg;
    private double glidePowerPos = Double.NaN;
    private double glidePowerNeg = Double.NaN;
    private int glideSamples;
    /** How far the shortest push carries the turret on, deg. */
    private double stepDeg = 0.3;
    /** How far the shortest push carries it when it has to turn back first (gear play), deg. */
    private double reverseStepDeg = 0.0;
    /** How much farther a push of two loops carries than a push of one. */
    private double twoStepRatio = 2.8;
    private double tolerance = Double.NaN;
    /** Servo power per deg/s as measured on this turret (NaN = not yet). */
    private double gainLearned = Double.NaN;
    private int gainSamples;
    /** Fastest speed seen under full power, deg/s (NaN = not yet). */
    private double topSpeedLearned = Double.NaN;
    /** How far apart the readings of a turret that stands still are, deg (0 = a steady reading). */
    private double flickerDeg;
    private boolean stalled;

    // The approach to the target the turret is settling on now.
    private int crossings;
    private int lastOutsideSign;
    private boolean lastMoveWasPush;
    private boolean smoothMoved;

    private double lastPower;

    // =====================================================================================
    // The update
    // =====================================================================================

    /**
     * Call once per loop.
     *
     * @param timeSec       a clock that only goes forward, seconds
     * @param angleDeg      measured turret angle (continuous, not wrapped)
     * @param errorDeg      wanted angle minus measured angle, along the way the turret must turn
     * @param targetJumped  true when the wanted angle was changed on purpose since the last
     *                      call (new target, new mode), so the change is not a target speed
     * @return servo power, not yet limited to the maximum power; if the owner sends
     *         something else to the servos it must say so with {@link #overridePower}
     */
    public double update(double timeSec, double angleDeg, double errorDeg, boolean targetJumped) {
        double targetDeg = angleDeg + errorDeg;
        double dt = timeSec - lastTimeSec;
        if (running && dt <= 1e-4 && dt >= 0.0) {
            // Called twice in the same instant: nothing new to work with.
            return lastPower;
        }
        boolean fresh = !running || dt < 0.0 || dt > STALE_SECONDS;
        if (fresh) {
            running = true;
            rawSpeed = 0.0;
            turretSpeed = 0.0;
            targetSpeed = 0.0;
            restLoops = 0;
            movingLoops = 0;
            historyCount = 0;
            drive = 0.0;
            effectivePower = 0.0;
            strongSinceSec = Double.NEGATIVE_INFINITY;
            fullSinceSec = Double.NaN;
            previousRawSpeed = 0.0;
            winDir = 0;
            recentCount = 0;
            quietSinceSec = Double.NaN;
            newTarget(targetDeg, timeSec, targetJumped);
        } else {
            lastDt = dt;
            loopSeconds += 0.1 * (dt - loopSeconds);
            previousRawSpeed = rawSpeed;
            rawSpeed = (angleDeg - lastAngleDeg) / dt;
            turretSpeed += SPEED_BLEND * (rawSpeed - turretSpeed);
            double step = targetDeg - lastTargetDeg;
            if (targetJumped || Math.abs(step) > Math.max(JUMP_DEGREES, 1.5 * maxSpeed * dt)) {
                targetSpeed = 0.0;
                newTarget(targetDeg, timeSec, targetJumped);
            } else {
                double raw = clip(step / dt, -maxSpeed, maxSpeed);
                targetSpeed += TARGET_BLEND * (raw - targetSpeed);
                if (Math.abs(targetDeg - anchorDeg) > STILL_BAND_DEGREES) {
                    anchorDeg = targetDeg;
                    anchorTimeSec = timeSec;
                    placeAngleDeg = Double.NaN;
                }
            }
        }

        if (watchReadings(timeSec, angleDeg)) {
            restLoops++;
            movingLoops = 0;
        } else {
            restLoops = 0;
            movingLoops++;
        }
        if (!fresh) {
            updateModel(lastTimeSec, timeSec, angleDeg);
        }
        lastTimeSec = timeSec;
        lastAngleDeg = angleDeg;
        lastTargetDeg = targetDeg;

        boolean wasStill = still;
        still = timeSec - anchorTimeSec >= STILL_SECONDS;
        if (still && !wasStill) {
            // The target has just come to rest: overshoots are counted from here.
            startApproach();
        }

        double power;
        if (!still) {
            power = follow(timeSec, errorDeg);
        } else {
            noteOvershoot(errorDeg);
            power = settle(timeSec, angleDeg, errorDeg);
        }
        lastPower = power;
        remember(timeSec, power);
        if (power != 0.0) {
            quietSinceSec = Double.NaN;
        } else if (Double.isNaN(quietSinceSec)) {
            quietSinceSec = timeSec;
        }
        return power;
    }

    /**
     * Takes in a new angle reading and says whether the turret stands still.
     *
     * <p>With a steady reading that is one loop's movement against {@link #REST_SPEED}. With a
     * reading that flickers one loop cannot tell: the flicker alone looks like speed. The
     * turret is then watched over as many loops as it takes for a real {@link #REST_SPEED} to
     * show above the flicker, and it stands still if all the readings of those loops lie as
     * close together as the flicker and that speed allow.
     */
    private boolean watchReadings(double timeSec, double angleDeg) {
        if (recentCount == RECENT) {
            System.arraycopy(recentTime, 1, recentTime, 0, RECENT - 1);
            System.arraycopy(recentAngle, 1, recentAngle, 0, RECENT - 1);
            recentCount--;
        }
        recentTime[recentCount] = timeSec;
        recentAngle[recentCount] = angleDeg;
        recentCount++;
        if (recentCount == 1 || !(Math.abs(angleDeg - placeAngleDeg) <= FLICKER_MAX)) {
            placeAngleDeg = angleDeg;
            placeSinceSec = timeSec;
        }
        watchFlicker();

        double allowed = FLICKER_MARGIN * flickerDeg;
        int steps = (int) Math.ceil(allowed / (REST_SPEED * Math.max(loopSeconds, 0.005)));
        steps = Math.max(1, Math.min(steps, RECENT - 1));
        restSteps = steps;
        int first = Math.max(0, recentCount - 1 - steps);
        double low = angleDeg;
        double high = angleDeg;
        for (int i = first; i < recentCount; i++) {
            low = Math.min(low, recentAngle[i]);
            high = Math.max(high, recentAngle[i]);
        }
        double seconds = timeSec - recentTime[first];
        double net = angleDeg - recentAngle[first];
        steadySpeed = seconds > 1e-6 ? net / seconds : 0.0;
        // Where it stands: the average of these readings without the oldest (with a steady
        // reading that is simply the newest one).
        int from = Math.min(first + 1, recentCount - 1);
        double sum = 0.0;
        for (int i = from; i < recentCount; i++) {
            sum += recentAngle[i];
        }
        steadyAngleDeg = sum / (recentCount - from);
        boolean standing = high - low <= REST_SPEED * seconds + allowed;
        if (!standing && Math.abs(net) > allowed) {
            lastMoveDir = net > 0.0 ? 1 : -1;
        }
        return standing;
    }

    /**
     * Measures how much the angle reading flickers. Once the servos have had no power for a
     * moment the turret stands still, so the spread the readings still show then is flicker.
     */
    private void watchFlicker() {
        if (Double.isNaN(quietSinceSec) || recentCount < FLICKER_READINGS) {
            return;
        }
        int first = recentCount - FLICKER_READINGS;
        if (recentTime[first] < quietSinceSec + QUIET_SECONDS) {
            return;
        }
        double low = recentAngle[first];
        double high = low;
        for (int i = first + 1; i < recentCount; i++) {
            low = Math.min(low, recentAngle[i]);
            high = Math.max(high, recentAngle[i]);
        }
        double spread = high - low;
        if (spread > 2.0 * FLICKER_MAX) {
            // Something turned the turret: that is movement, not flicker.
            return;
        }
        spread = Math.min(spread, FLICKER_MAX);
        flickerDeg += (spread > flickerDeg ? FLICKER_UP : FLICKER_DOWN) * (spread - flickerDeg);
    }

    /**
     * For a turret that is being driven and should be moving.
     *
     * @return true if it stands still all the same: by the readings of the last loops, or,
     *         where those cannot tell (a flicker that has not been measured yet, or one that
     *         has just grown), because it has not left its place for a while
     */
    private boolean standsStuck() {
        return restLoops >= REST_LOOPS
                || !Double.isNaN(placeAngleDeg) && lastTimeSec - placeSinceSec >= PLACE_SECONDS;
    }

    /** A push moved the turret if a single reading of the angle changed by at least this, deg. */
    private double moveThreshold() {
        return MIN_MOVE_DEGREES + MOVE_FLICKER_SHARE * flickerDeg;
    }

    /** The same for a turret that stands still again, whose angle is the average of several readings. */
    private double steadyMoveThreshold() {
        return MIN_MOVE_DEGREES + STEADY_FLICKER_SHARE * flickerDeg;
    }

    /** A speed read off two readings may be wrong by this much through the flicker alone, deg/s. */
    private double flickerSpeed() {
        return FLICKER_MARGIN * flickerDeg / Math.max(lastDt, 0.005);
    }

    /**
     * Tells the controller that the servos were sent something other than what
     * {@link #update} returned in this loop (a power limit, a soft stop, a freeze).
     */
    public void overridePower(double power) {
        if (historyCount > 0) {
            historyPower[historyCount - 1] = power;
        }
        lastPower = power;
        if (power != 0.0) {
            quietSinceSec = Double.NaN;
        }
    }

    /** The target is on the move (or only just changed): the smooth law follows it. */
    private double follow(double timeSec, double errorDeg) {
        if (phase != Phase.TRACK) {
            phase = Phase.TRACK;
        }
        double absError = Math.abs(errorDeg);
        if (absError <= getToleranceDeg() && Math.abs(targetSpeed) < HOLD_SPEED
                && Math.abs(turretSpeed) < HOLD_SPEED + flickerSpeed()) {
            // As good as there and nothing is really moving: do not nibble at it.
            stuckSinceSec = Double.NaN;
            return 0.0;
        }
        double power = smoothPower(errorDeg, targetSpeed, true);
        int dir = errorDeg >= 0.0 ? 1 : -1;
        double start = learnedStartPower(dir);
        boolean lagging = absError > getToleranceDeg() + Math.max(0.0, holdToleranceDeg - fineToleranceDeg);
        if (standsStuck() && lagging) {
            // Standing still behind the target: it gets at least the power that starts it, and
            // the longer it still stands, the more. (The smooth law asks for too little to
            // start a standing turret when the error is small; and where the power that starts
            // it was learned too low, the turret also stands under more than that.)
            if (Double.isNaN(stuckSinceSec)) {
                stuckSinceSec = timeSec;
                stuckAtMaxSinceSec = Double.NaN;
            }
            double stuckFor = timeSec - stuckSinceSec;
            double answer = rampAfterSeconds();
            double kick = start;
            if (stuckFor > answer) {
                kick = start * Math.exp(PUSH_RAMP_RATE * (stuckFor - answer));
                if (stuckFor >= 2.0 * answer) {
                    // Whatever it was given all through the last two answer times, it stands
                    // under that as well: so starting it takes more than that. Only power it
                    // has had that long counts, not what the smooth law asks for right now:
                    // behind a target that speeds up, that has only just been raised. (And
                    // where the angle is not being measured at all, climbing on from the
                    // power the turret already gets finds that out before it has turned far.)
                    double stoodUnder = leastPowerSince(timeSec - 2.0 * answer, dir);
                    kick = Math.max(kick, stoodUnder * Math.exp(PUSH_RAMP_RATE * answer));
                }
                kick = Math.min(maxStartPower, kick);
            }
            if (kick >= maxStartPower - 1e-9) {
                if (Double.isNaN(stuckAtMaxSinceSec)) {
                    stuckAtMaxSinceSec = timeSec;
                } else if (timeSec - stuckAtMaxSinceSec >= rampAfterSeconds()) {
                    // The strongest push allowed, held long enough to show, and nothing moved.
                    stalled = true;
                }
            }
            pushDir = dir;
            pushPower = kick;
            return dir * Math.max(kick, power * dir);
        }
        if (!Double.isNaN(stuckSinceSec)) {
            if (restLoops == 0 && pushPower > learnedStartPower(pushDir) * 1.02) {
                // It took more than the learned push power to start it.
                confirmStartPower(pushDir, pushPower * PUSH_RAMP_BACKOFF);
            }
            stuckSinceSec = Double.NaN;
        }
        return power;
    }

    /** The target stands still: get the turret onto it and then leave it alone. */
    private double settle(double timeSec, double angleDeg, double errorDeg) {
        double readAngleDeg = angleDeg;
        double readErrorDeg = errorDeg;
        if (restLoops >= REST_LOOPS) {
            // Standing still: it stands at the average of the last readings, not at the newest
            // one alone (the two are the same unless the reading flickers).
            errorDeg += angleDeg - steadyAngleDeg;
            angleDeg = steadyAngleDeg;
        }
        double absError = Math.abs(errorDeg);
        double band = bandFor(errorDeg >= 0.0 ? 1 : -1);

        if (phase == Phase.HOLD) {
            boolean leave;
            if (!holdChecked) {
                // Let go on the way in: once the turret stands still, see where it ended up.
                if (restLoops < REST_LOOPS) {
                    return 0.0;
                }
                holdChecked = absError <= band;
                leave = !holdChecked;
            } else {
                if (absError > band + Math.max(0.0, holdToleranceDeg - fineToleranceDeg)) {
                    outsideLoops++;
                } else {
                    outsideLoops = 0;
                }
                // Pushed or drifted off target.
                leave = outsideLoops >= 2;
            }
            if (!leave) {
                return 0.0;
            }
            phase = Phase.TRACK;
        }

        if (phase == Phase.PUSH) {
            double elapsed = timeSec - pushStartSec;
            // While it is being pushed the newest reading counts: the average would be late.
            double moved = (readAngleDeg - pushStartAngleDeg) * pushDir;
            if (!pushMoved && moved >= moveThreshold()) {
                pushMoved = true;
                if (!pushRamped) {
                    noteWorkingPower(pushDir, pushPower);
                }
                if (pushRamped) {
                    // This much power started it. A little less than the power it was seen
                    // at (the turret answers late), but more than what failed before.
                    confirmStartPower(pushDir, Math.max(pushPower * PUSH_RAMP_BACKOFF,
                            Math.min(pushPower, pushFailedPower * 1.08)));
                }
            }
            boolean passed = readErrorDeg * pushDir <= 0.0;
            boolean counted = pushLoops > 0;
            boolean end = counted ? pushLoopsDone >= pushLoops || passed : pushMoved || passed;
            // The strongest push allowed, held long enough to show: more will not come of it.
            boolean spent = !Double.isNaN(pushAtMaxSinceSec)
                    && timeSec - pushAtMaxSinceSec >= rampAfterSeconds();
            if (!end && !spent && elapsed < PUSH_MAX_SECONDS) {
                pushLoopsDone++;
                if (!counted && !pushMoved && elapsed >= rampAfterSeconds()) {
                    // Nothing moves: the push is too weak. Make it stronger until it does.
                    if (!pushRamped) {
                        pushFailedPower = pushPower;
                    }
                    pushPower = Math.min(maxStartPower,
                            pushPower * Math.exp(PUSH_RAMP_RATE * lastDt) + PUSH_RAMP_ADD * lastDt);
                    pushRamped = true;
                    if (Double.isNaN(pushAtMaxSinceSec) && pushPower >= maxStartPower - 1e-9) {
                        pushAtMaxSinceSec = timeSec;
                    }
                }
                return pushDir * pushPower;
            }
            // The push is over: whether the turret stays in its place counts from here.
            placeAngleDeg = Double.NaN;
            if (pushLoops == 0 && pushMoved && !passed) {
                // Started from far off: the smooth law takes it from here.
                phase = Phase.TRACK;
                lastMoveWasPush = false;
                smoothMoved = true;
                stalled = false;
                return Math.max(pushPower, smoothPower(errorDeg, 0.0, false) * pushDir) * pushDir;
            }
            phase = Phase.WAIT;
            pushEndSec = timeSec;
        }

        if (phase == Phase.WAIT) {
            double waited = timeSec - pushEndSec;
            boolean atRest = restLoops >= REST_LOOPS;
            // Where the push left the turret is known once it stands still and has had the
            // time to answer the push. With a reading that flickers that is the average of
            // several readings, and all of them have to be from after that time.
            boolean settled = atRest && waited >= rampAfterSeconds() + (restSteps - 1) * loopSeconds;
            boolean moved = (angleDeg - pushStartAngleDeg) * pushDir
                    >= (atRest ? steadyMoveThreshold() : moveThreshold());
            boolean done = restSteps > 1 ? settled : atRest && (moved || waited >= rampAfterSeconds());
            // A turret that is not seen to stand still after that long is waited for a little
            // longer: by then the servos have been without power for long enough to measure
            // the flicker of the reading, which is the likely reason.
            double longest = Math.max(PUSH_MAX_WAIT_SECONDS, QUIET_SECONDS + (FLICKER_READINGS + 3) * loopSeconds)
                    + (restSteps - 1) * loopSeconds;
            if (!done && waited < longest) {
                return 0.0;
            }
            boolean pushed = judgePush(angleDeg, errorDeg, restLoops >= REST_LOOPS);
            if (absError <= band) {
                return enterHold(true);
            }
            if (!pushed) {
                // The push did nothing: the same short push again, which by now has a little
                // more power. Not a push that is held until the turret moves: by the time the
                // movement shows, that has carried the turret far past where a short one ends.
                return startPush(timeSec, angleDeg, errorDeg, 0.0);
            }
            phase = Phase.TRACK;
        }

        // TRACK with a target that stands still.
        if (absError <= band && Math.abs(turretSpeed) <= HOLD_SPEED + flickerSpeed()
                && Math.abs(steadySpeed) <= HOLD_SPEED) {
            return enterHold(restLoops >= REST_LOOPS);
        }
        if (Math.abs(steadySpeed) > 3.0 * REST_SPEED) {
            // Moving under the smooth law: an overshoot from here on is not a push's doing.
            lastMoveWasPush = false;
            smoothMoved = true;
        }
        double power = smoothPower(errorDeg, 0.0, false);
        if (standsStuck() && absError > band) {
            int dir = errorDeg >= 0.0 ? 1 : -1;
            if (Math.abs(power) <= PUSH_TAKEOVER * learnedStartPower(dir)) {
                // Standing still, and the smooth law is too weak here to start the turret.
                if (smoothMoved) {
                    // What it came to rest under is the power the servos last acted on, not
                    // the power the law asks for now that the turret stands.
                    noteStall(dir, Math.min(Math.abs(power), Math.max(0.0, effectivePower * dir)));
                }
                stuckSinceSec = Double.NaN;
                return startPush(timeSec, angleDeg, errorDeg, 0.0);
            }
            // The smooth law pushes harder than a push would. Give the turret the time it
            // needs to answer; if it still stands, starting it takes more than this.
            if (Double.isNaN(stuckSinceSec)) {
                stuckSinceSec = timeSec;
            } else if (timeSec - stuckSinceSec >= 2.0 * rampAfterSeconds() && Math.abs(power) < maxStartPower) {
                stuckSinceSec = Double.NaN;
                return startPush(timeSec, angleDeg, errorDeg, Math.abs(power));
            }
        } else {
            stuckSinceSec = Double.NaN;
        }
        return power;
    }

    /**
     * The band the turret is left alone in, for an error that needs the turret to turn the
     * given way. A correction is only worth making if it is expected to end closer to the
     * target than the turret is now: so never finer than half the smallest step a push can
     * make, and where the turret would have to turn back first, half the (larger) step it
     * makes then.
     */
    private double bandFor(int dir) {
        double band = getToleranceDeg();
        if (lastMoveDir != 0 && dir != lastMoveDir) {
            band = Math.max(band, Math.min(0.5 * reverseStepDeg, maxToleranceDeg));
        }
        return band;
    }

    /** How long a push may show nothing before it is taken to be too weak, s. */
    private double rampAfterSeconds() {
        return Math.max(pushSettleSeconds, 2.5 * loopSeconds);
    }

    private double enterHold(boolean checked) {
        if (phase != Phase.HOLD) {
            phase = Phase.HOLD;
            heldNext = false;
            outsideLoops = 0;
            holdChecked = checked;
            if (crossings == 0 && !Double.isNaN(tolerance)) {
                // Settled without going past the target: try a tighter band next time.
                tolerance = Math.max(fineToleranceDeg, tolerance * 0.85);
            }
        }
        return 0.0;
    }

    // =====================================================================================
    // The smooth law
    // =====================================================================================

    /**
     * Wanted speed in proportion to the error, less what the turret will still coast; power
     * from the wanted speed, plus the friction of a turret that moves.
     */
    private double smoothPower(double errorDeg, double targetSpeedDegSec, boolean taper) {
        int dir = errorDeg >= 0.0 ? 1 : -1;
        double absError = Math.abs(errorDeg);
        double closing = (rawSpeed - targetSpeedDegSec) * dir;
        // Position gain: as high as the dead time of the loop allows without swinging past.
        double gain = approachRatio / Math.max(0.01, servoDelaySeconds + 0.5 * loopSeconds);
        // The turret follows the power late; taking its own speed off the error makes up
        // for that (where the turret will be once it has caught up with the power).
        double top = topSpeed();
        double perSpeed = cautiousPowerPerSpeed();
        double relative = clip(gain * (absError - lagSeconds * closing), -top, top);
        double wanted = clip(targetSpeedDegSec + dir * relative, -top, top);
        // The power that makes up for friction goes the way the turret is asked to go. While
        // the turret still moves the other way it is left out: friction then helps to stop.
        if (Math.abs(turretSpeed) > REST_SPEED + flickerSpeed() && turretSpeed * wanted < 0.0) {
            return perSpeed * wanted;
        }
        int sign = wanted >= 0.0 ? 1 : -1;
        if (Math.abs(wanted) >= top) {
            // As fast as it goes: full power, whatever the servo gain is taken to be.
            return sign;
        }
        double share = 1.0;
        if (taper) {
            // Following a target: near zero speed the direction flips with every bit of
            // noise, so the friction power fades out there.
            share = clip(Math.max(Math.abs(wanted), Math.abs(turretSpeed)) / Math.max(0.1, frictionSpeed), 0.0, 1.0);
        }
        // Onto a target that stands still, a little more than the measured friction: a little
        // too much and the turret still glides onto the target, too little and it stops short.
        double friction = sign * (taper ? 1.0 : FRICTION_MARGIN) * glidePower(sign) * share;
        return friction + perSpeed * wanted;
    }

    // =====================================================================================
    // The turret model and the friction it shows
    // =====================================================================================

    /**
     * @return the least power that way the servos were given at any time since then; 0 if it
     *         was not that way all the time, or the record does not go back that far
     */
    private double leastPowerSince(double fromSec, int dir) {
        double least = Double.POSITIVE_INFINITY;
        for (int i = historyCount - 1; i >= 0; i--) {
            least = Math.min(least, historyPower[i] * dir);
            if (historyTime[i] <= fromSec) {
                // The command that was in force at that time: the record covers it all.
                return Math.max(0.0, least);
            }
        }
        return 0.0;
    }

    private void remember(double timeSec, double power) {
        if (historyCount == HISTORY) {
            System.arraycopy(historyTime, 1, historyTime, 0, HISTORY - 1);
            System.arraycopy(historyPower, 1, historyPower, 0, HISTORY - 1);
            historyCount--;
        }
        historyTime[historyCount] = timeSec;
        historyPower[historyCount] = power;
        historyCount++;
        if (Math.abs(power) > flatOutPower(power >= 0.0 ? 1 : -1)) {
            strongSinceSec = timeSec;
        }
    }

    /**
     * Carries the model from one loop to the next and compares it with the turret.
     * {@link #drive} is the power the turret "feels" now: the commands, late by the servo
     * delay and smoothed by the turret's own time constant. A turret without friction would
     * turn at drive / kV; what is missing is friction.
     */
    private void updateModel(double fromSec, double toSec, double angleDeg) {
        double before = drive;
        stepCount = 0;
        drive = advance(drive, fromSec, toSec, servoDelaySeconds, Math.max(0.005, lagSeconds));
        watchTopSpeed(toSec);
        watchGain(toSec - fromSec, angleDeg);
        if (restLoops > 0) {
            // Standing still, friction takes up whatever power there is. A turret that then
            // starts to move starts from the friction as it is known so far, so the
            // measurement moves from there toward the truth and never jumps.
            drive = clip(drive, -glidePowerRaw(-1), glidePowerRaw(1));
            return;
        }
        double speed = Math.abs(rawSpeed);
        if (movingLoops < 2 || speed < FRICTION_MIN_SPEED + flickerSpeed() || speed > FRICTION_MAX_SPEED
                || toSec - strongSinceSec < 3.0 * lagSeconds + servoDelaySeconds) {
            // Too slow or too fast to tell, or just after a full-power stretch (the model
            // does not know where the servos top out).
            return;
        }
        int dir = rawSpeed >= 0.0 ? 1 : -1;
        double sample = 0.5 * (before + drive) * dir - powerPerSpeed() * speed;
        // Only while the servos really drive the turret: with less power than the friction
        // it shows, the turret is coasting, and a coasting turret says nothing about the
        // power it takes to keep it moving.
        if (sample <= 0.0 || effectivePower * dir < sample) {
            return;
        }
        double learned = glidePowerRaw(dir);
        // The first few samples count for more: the starting value is only a guess.
        double blend = glideSamples < 6 ? 2.0 * FRICTION_BLEND : FRICTION_BLEND;
        glideSamples++;
        setGlidePower(dir, learned + blend * (Math.min(sample, maxStartPower) - learned));
    }

    /** The model's drive at {@code toSec}, from its value at {@code fromSec}. */
    private double advance(double value, double fromSec, double toSec, double delay, double tau) {
        // The command in effect at fromSec: the newest one written at least `delay` before.
        int index = -1;
        for (int i = historyCount - 1; i >= 0; i--) {
            if (historyTime[i] + delay <= fromSec) {
                index = i;
                break;
            }
        }
        double t = fromSec;
        while (t < toSec) {
            double next = index + 1 < historyCount ? historyTime[index + 1] + delay : Double.POSITIVE_INFINITY;
            double end = Math.min(toSec, next);
            if (end > t) {
                double u = index >= 0 ? historyPower[index] : 0.0;
                value = u + (value - u) * Math.exp(-(end - t) / tau);
                effectivePower = u;
                if (stepCount < STEP) {
                    stepPower[stepCount] = u;
                    stepSeconds[stepCount] = end - t;
                    stepCount++;
                }
                t = end;
            }
            if (next <= toSec) {
                index++;
            } else {
                break;
            }
        }
        return value;
    }

    // =====================================================================================
    // The servo gain, measured
    // =====================================================================================

    /**
     * Reads the servo gain (power per deg/s) from the turret's own moves. Over any stretch of
     * motion in one direction, the power the servos acted on, summed over time, went into
     * three things: friction (friction power x time), distance (gain x degrees moved) and
     * speed gained (gain x lag x change of speed). The first is measured separately and the
     * third is small when the stretch starts and ends at about the same speed, so the gain
     * follows from the distance. A sum over the whole stretch does not depend on knowing the
     * servo delay or the turret's time constant exactly, which is what makes it trustworthy.
     */
    private void watchGain(double dt, double angleDeg) {
        double moving = REST_SPEED + flickerSpeed();
        int dir = rawSpeed > moving ? 1 : rawSpeed < -moving ? -1 : 0;
        if (dir == 0 && restLoops == 0 && winDir != 0) {
            // Too slow to tell from the flicker of the reading, but not standing: it goes on.
            dir = winDir;
        }
        if (winDir != 0 && dir != winDir) {
            if (dir == 0) {
                // Came to rest: the stretch is complete.
                readGain(angleDeg, 0.0);
            }
            winDir = 0;
        }
        if (dir == 0) {
            return;
        }
        boolean starting = winDir == 0;
        if (starting) {
            openStretch(dir, angleDeg - rawSpeed * dt, 0.0);
        }
        double friction = glidePower(dir);
        for (int i = 0; i < stepCount; i++) {
            if (starting && stepPower[i] * dir <= friction) {
                // In the loop it starts in, the turret still stood while the power was low.
                continue;
            }
            if (winCount == STRETCH) {
                winTooLong = true;
                break;
            }
            winPower[winCount] = stepPower[i];
            winSeconds[winCount] = stepSeconds[i];
            winCount++;
            winTime += stepSeconds[i];
        }
        if (winTime >= GAIN_PIECE_SECONDS) {
            // Still going (following a target that moves): read this piece, start the next.
            readGain(angleDeg, rawSpeed);
            openStretch(dir, angleDeg, rawSpeed);
        } else if (gainSamples == 0 && !gainMeasured && !winReadEarly && winStartSpeed == 0.0
                && rawSpeed * dir < previousRawSpeed * dir
                && lagSeconds * rawSpeed * dir <= 0.15 * (angleDeg - winStartAngleDeg) * dir) {
            // The very first move: do not wait for the turret to stand still. Once it slows
            // down, what speed it still has matters little next to the distance covered.
            winReadEarly = true;
            readGain(angleDeg, rawSpeed);
        }
    }

    private void openStretch(int dir, double angleDeg, double speed) {
        winDir = dir;
        winStartAngleDeg = angleDeg;
        winStartSpeed = speed;
        winCount = 0;
        winTooLong = false;
        winReadEarly = false;
        winTime = 0.0;
    }

    private void readGain(double angleDeg, double endSpeed) {
        double moved = (angleDeg - winStartAngleDeg) * winDir;
        double carried = lagSeconds * (endSpeed - winStartSpeed) * winDir;
        if (moved < GAIN_MIN_DEGREES || winCount == 0 || winTooLong || Math.abs(carried) > 0.3 * moved) {
            return;
        }
        double friction = glidePower(winDir);
        double top = topSpeed();
        double distance = moved + carried;
        if (winStartSpeed != 0.0) {
            // A piece cut out of a longer motion. If the servos were flat out all through
            // it, it says nothing, and there is no telling from the piece alone: so only
            // pieces with power that is surely below flat out are used.
            double peak = 0.0;
            for (int i = 0; i < winCount; i++) {
                peak = Math.max(peak, Math.abs(winPower[i]));
            }
            if (peak > flatOutPower(winDir)) {
                return;
            }
        }
        // The power above friction, summed over time. Where the servos were flat out, more
        // power gave no more speed: there only the flat-out power counts, and that depends
        // on the gain itself, so the sum is worked out a few times over.
        double deadBand = clip(deadBandShare, 0.0, 1.0) * friction;
        double perSpeed = Double.POSITIVE_INFINITY;
        double flatSeconds = 0.0;
        for (int pass = 0; pass < 16; pass++) {
            double level = perSpeed * top;
            double sum = 0.0;
            flatSeconds = 0.0;
            for (int i = 0; i < winCount; i++) {
                double along = winPower[i] * winDir;
                double net;
                if (along >= deadBand) {
                    net = along - friction;
                } else {
                    // Power the servos ignore (the turret only coasts against its friction),
                    // or power the other way (they brake).
                    net = Math.min(along + deadBand, 0.0) - (friction - deadBand);
                }
                if (net > level) {
                    net = level;
                    flatSeconds += winSeconds[i];
                }
                sum += net * winSeconds[i];
            }
            double next = sum / distance;
            boolean settled = Math.abs(next - perSpeed) <= 1e-3 * Math.abs(next);
            perSpeed = next;
            if (settled) {
                break;
            }
        }
        if (!(perSpeed > 0.0) || flatSeconds * top > GAIN_MAX_FLAT_SHARE * moved) {
            return;
        }
        double net = perSpeed * distance;
        if (net < GAIN_MIN_NET_SHARE * (net + friction * winTime)) {
            // Nearly all of it went into friction: too slow a stretch to tell.
            return;
        }
        double sample = clip(perSpeed, GAIN_MIN_SHARE * kV, GAIN_MAX_SHARE * kV);
        double from = powerPerSpeed();
        double blend = gainMeasured ? 0.2 : gainSamples == 0 ? 0.6 : gainSamples < 4 ? 0.4 : 0.2;
        gainLearned = from + blend * (sample - from);
        gainSamples++;
    }

    /** The fastest the turret goes: its speed once full power has acted for a while. */
    private void watchTopSpeed(double timeSec) {
        if (Math.abs(effectivePower) < 0.97 || effectivePower * rawSpeed <= 0.0) {
            fullSinceSec = Double.NaN;
            return;
        }
        if (Double.isNaN(fullSinceSec)) {
            fullSinceSec = timeSec;
            return;
        }
        double speed = Math.abs(rawSpeed);
        if (timeSec - fullSinceSec < 0.3 || speed < 0.3 * maxSpeed
                || Math.abs(rawSpeed - previousRawSpeed) > 0.06 * speed) {
            return;
        }
        double learned = topSpeed();
        learned += (speed > learned ? 0.5 : 0.1) * (speed - learned);
        topSpeedLearned = clip(learned, 0.5 * maxSpeed, 1.3 * maxSpeed);
    }

    /** Servo power per deg/s: as measured on this turret, or the tunable until then. */
    private double powerPerSpeed() {
        return Double.isNaN(gainLearned) ? kV : gainLearned;
    }

    /**
     * The servo gain the smooth law works with. While it is only a guess the law takes less
     * of it: too little only makes the first moves slower, too much makes the turret swing.
     */
    private double cautiousPowerPerSpeed() {
        double share = gainMeasured || gainSamples >= 3 ? 1.0 : gainSamples == 2 ? 0.9 : gainSamples == 1 ? 0.8 : 0.65;
        return share * powerPerSpeed();
    }

    private double topSpeed() {
        return Double.isNaN(topSpeedLearned) ? maxSpeed : topSpeedLearned;
    }

    /**
     * Commands above this may already have the servos flat out (where more power gives no
     * more speed). Until the gain has been measured, the steepest servo is assumed.
     */
    private double flatOutPower(int dir) {
        double perSpeed = gainSamples >= 2 ? gainLearned : GAIN_MIN_SHARE * kV;
        return glidePower(dir) + FLAT_OUT_MARGIN * perSpeed * topSpeed();
    }

    // =====================================================================================
    // Pushes
    // =====================================================================================

    /**
     * @param stuckPower 0 for a normal push; otherwise the power the turret already stands
     *                   still under, which the push then has to be stronger than
     */
    private double startPush(double timeSec, double angleDeg, double errorDeg, double stuckPower) {
        pushDir = errorDeg >= 0.0 ? 1 : -1;
        if (stuckPower > 0.0) {
            // It stands still under this much: a push has to be stronger than that.
            noteWeakPush(pushDir, stuckPower);
        }
        pushPower = learnedStartPower(pushDir);
        pushFailedPower = 0.0;
        // One loop of power, two loops, or (far away) only start it and let the smooth law
        // carry on. How far one and two loops carry is learned from the pushes themselves.
        // Rather a push that ends short than one that goes past: a second push the same way
        // is cheap, turning back is not. (A push is also held until the turret moves when a
        // short push of the greatest power moved nothing.)
        double absError = Math.abs(errorDeg);
        double twoStep = stepDeg * twoStepRatio;
        pushReversal = false;
        if (heldNext || absError >= PUSH_RANGE * twoStep) {
            pushLoops = 0;
        } else if (lastMoveDir != 0 && pushDir != lastMoveDir) {
            pushLoops = 1;
            pushReversal = true;
        } else {
            pushLoops = absError + 0.5 * getToleranceDeg() < twoStep ? 1 : 2;
        }
        heldNext = false;
        pushLoopsDone = 1;
        pushMoved = false;
        pushRamped = false;
        pushStartSec = timeSec;
        pushAtMaxSinceSec = Double.NaN;
        pushStartAngleDeg = angleDeg;
        pushStartErrorDeg = Math.abs(errorDeg);
        phase = Phase.PUSH;
        lastMoveWasPush = true;
        smoothMoved = false;
        return pushDir * pushPower;
    }

    /**
     * Looks at what the last push did and adjusts what was learned.
     *
     * @param standing true if the turret stands still again (the angle is then the average of
     *                 the last readings)
     * @return false if the push moved nothing
     */
    private boolean judgePush(double angleDeg, double errorDeg, boolean standing) {
        double moved = (angleDeg - pushStartAngleDeg) * pushDir;
        if (moved < (standing ? steadyMoveThreshold() : moveThreshold())) {
            if (pushLoops > 0 && pushPower >= maxStartPower - 1e-9) {
                // The greatest push power, but only for a loop or two: where the gears have
                // play, that may all have gone into taking up the play. It says nothing about
                // the turret being blocked. The next push is held until the turret moves, and
                // only a held push can find it blocked.
                heldNext = true;
                return false;
            }
            if (pushReversal) {
                // The first push after turning back may only have taken up the play in the
                // gears. So the next try is stronger, but this is no proof that a push of this
                // power cannot move the turret: the power may come down again later.
                confirmStartPower(pushDir,
                        Math.max(learnedStartPower(pushDir), pushPower * PUSH_MORE + PUSH_MORE_ADD));
            } else {
                noteWeakPush(pushDir, pushPower);
            }
            return false;
        }
        stalled = false;
        lastMoveDir = pushDir;
        boolean counted = pushLoops > 0;
        if (counted) {
            noteWorkingPower(pushDir, pushPower);
            if (pushEndSec - pushStartSec > LONG_PUSH * pushLoops * loopSeconds) {
                // A loop took much longer than usual while the push was on, so it pushed for
                // longer than it was meant to. How far that went says nothing about an
                // ordinary push.
                return true;
            }
        }
        lastPushMovedDeg = moved;
        double sample = clip(moved, 0.02, 4.0);
        // The shortest push carried farther than the band is wide, and a weaker one is not
        // known to fail: push less, and expect the weaker push to carry less far. Only where
        // a weaker push would not move the turret at all is this the smallest step the
        // mechanism can make, which the band has to make room for.
        double wanted = 2.0 * fineToleranceDeg;
        boolean pushLess = pushLoops == 1 && sample > wanted && canPushLess(pushDir);
        double less = sample > 3.0 * wanted ? 0.7 : 0.88;
        if (pushLess) {
            learnStartPower(pushDir, learnedStartPower(pushDir) * less);
            lastPushMovedDeg = Math.max(wanted, sample * less * less);
        }
        if (pushReversal && pushLoops > 0) {
            // The shortest push, after turning back. Quick to believe it is large, slow to
            // believe it is small: taking a step for smaller than it is makes the turret hop
            // from side to side.
            reverseStepDeg = pushLess ? lastPushMovedDeg
                    : sample > reverseStepDeg ? sample : reverseStepDeg + 0.3 * (sample - reverseStepDeg);
        } else if (pushLoops == 1) {
            stepDeg = pushLess ? lastPushMovedDeg
                    : sample > stepDeg ? sample : stepDeg + 0.3 * (sample - stepDeg);
        } else if (pushLoops == 2 && pushLoopsDone == 2) {
            double ratio = clip(moved / Math.max(0.02, stepDeg), 1.2, 6.0);
            twoStepRatio += 0.5 * (ratio - twoStepRatio);
        }
        double past = -errorDeg * pushDir;
        if (!pushLess && past > getToleranceDeg() && !pushReversal) {
            // Went past the far side of the band: push more gently next time. Far past: much.
            boolean gross = moved > 3.0 * Math.max(pushStartErrorDeg, 0.3);
            learnStartPower(pushDir, learnedStartPower(pushDir) * (gross ? 0.7 : 0.88));
        }
        return true;
    }

    /** A push of this power moved nothing: the next one has to be stronger. */
    private void noteWeakPush(int dir, double power) {
        if (power >= maxStartPower - 1e-9) {
            // The strongest push allowed, and nothing moved.
            stalled = true;
            return;
        }
        noteFailedPower(dir, power);
        confirmStartPower(dir, Math.max(learnedStartPower(dir), power * PUSH_MORE + PUSH_MORE_ADD));
    }

    /** The turret came to rest under the smooth law: starting it from rest takes more than that. */
    private void noteStall(int dir, double power) {
        double stallPower = Math.abs(power);
        if (learnedStartPower(dir) < 1.05 * stallPower) {
            learnStartPower(dir, 1.05 * stallPower);
        }
        if (glidePowerRaw(dir) < 0.95 * stallPower) {
            // It could not keep moving on this: the friction is at least about that.
            setGlidePower(dir, 0.95 * stallPower);
        }
        smoothMoved = false;
    }

    /** Watches for the turret going from one side of the band to the other. */
    private void noteOvershoot(double errorDeg) {
        double absError = Math.abs(errorDeg);
        if (absError <= getToleranceDeg()) {
            return;
        }
        int sign = errorDeg > 0.0 ? 1 : -1;
        if (lastOutsideSign != 0 && sign != lastOutsideSign) {
            crossings++;
            if (crossings >= (lastMoveWasPush ? 2 : 3)) {
                // Still going back and forth: stop in a wider band. After pushes: wide enough
                // for the hop the last push made, so the next landing is inside it.
                double wider = getToleranceDeg() * 1.4;
                if (lastMoveWasPush) {
                    wider = Math.max(wider, 0.5 * lastPushMovedDeg);
                } else if (phase == Phase.TRACK && steadySpeed * lastOutsideSign > 3.0 * REST_SPEED) {
                    // The smooth law drove the turret across the target once more (it is the
                    // turret that moved across, not the target): the law pulls too hard close
                    // to the target, and what pulls there is the power added for friction. So
                    // the friction is less than it was taken for. (If that is wrong the
                    // turret stops short instead, which shows the friction it stopped under.)
                    setGlidePower(1, SWING_FRICTION_SHARE * glidePowerRaw(1));
                    setGlidePower(-1, SWING_FRICTION_SHARE * glidePowerRaw(-1));
                }
                tolerance = Math.min(Math.max(maxToleranceDeg, fineToleranceDeg), wider);
            }
        }
        lastOutsideSign = sign;
    }

    private void startApproach() {
        crossings = 0;
        lastOutsideSign = 0;
    }

    private void newTarget(double targetDeg, double timeSec, boolean onPurpose) {
        anchorDeg = targetDeg;
        // A target set on purpose is taken to stand still until it is seen to move.
        anchorTimeSec = onPurpose ? timeSec - STILL_SECONDS : timeSec;
        still = false;
        phase = Phase.TRACK;
        placeAngleDeg = Double.NaN;
        lastMoveWasPush = false;
        smoothMoved = false;
        heldNext = false;
        outsideLoops = 0;
        stuckSinceSec = Double.NaN;
        startApproach();
    }

    // =====================================================================================
    // What was learned
    // =====================================================================================

    private double learnedStartPower(int dir) {
        double learned = dir >= 0 ? startPowerPos : startPowerNeg;
        if (Double.isNaN(learned)) {
            learned = startPower;
        }
        if (!(dir >= 0 ? startPosConfirmed : startNegConfirmed)) {
            // Nothing has shown yet that a weaker push would fail, so this power may be far
            // too much: the first guess, or the guess made weaker a few times. A turret whose
            // measured friction is far below it starts on less too, and a push that is too
            // strong does more harm (it swings past, and the band is widened to hide it) than
            // one that has to be given again a little stronger.
            learned = Math.min(learned, frictionBound(dir));
        }
        return clip(learned, minStartPower, maxStartPower);
    }

    /** The most a push from rest should need, going by the measured friction of the moving turret. */
    private double frictionBound(int dir) {
        double glide = dir >= 0 ? glidePowerPos : glidePowerNeg;
        if (Double.isNaN(glide)) {
            glide = dir >= 0 ? glidePowerNeg : glidePowerPos;
        }
        return Double.isNaN(glide) ? Double.POSITIVE_INFINITY : glide / Math.max(0.1, kineticShare);
    }

    /** Learns a push power that is known to be needed: a weaker push was not enough. */
    private void confirmStartPower(int dir, double value) {
        // Until the other way has been measured too, it is taken to be the same.
        boolean both = dir >= 0 ? !startNegMeasured : !startPosMeasured;
        if (dir >= 0 || both) {
            startPosConfirmed = true;
        }
        if (dir < 0 || both) {
            startNegConfirmed = true;
        }
        learnStartPower(dir, value);
    }

    private void learnStartPower(int dir, double value) {
        // Not below what was seen to move nothing.
        double floor = dir >= 0 ? failedPowerPos : failedPowerNeg;
        value = clip(Math.max(value, 1.04 * floor), minStartPower, maxStartPower);
        // Until the other way has been measured too, take it to be the same.
        if (dir >= 0) {
            startPowerPos = value;
            if (!startNegMeasured) {
                startPowerNeg = value;
            }
            startPosMeasured = true;
        } else {
            startPowerNeg = value;
            if (!startPosMeasured) {
                startPowerPos = value;
            }
            startNegMeasured = true;
        }
    }

    /** @return true if a push weaker than the learned one is not known to move nothing */
    private boolean canPushLess(int dir) {
        double floor = Math.max(minStartPower, 1.04 * (dir >= 0 ? failedPowerPos : failedPowerNeg));
        return learnedStartPower(dir) > 1.01 * floor;
    }

    /** A push of this power, long enough to show, moved nothing. */
    private void noteFailedPower(int dir, double power) {
        if (power >= maxStartPower - 1e-9) {
            // That is not friction any more: the turret is blocked. Nothing to learn from it.
            return;
        }
        if (dir >= 0) {
            failedPowerPos = Math.max(failedPowerPos, power);
        } else {
            failedPowerNeg = Math.max(failedPowerNeg, power);
        }
    }

    /** A push of this power moved the turret: weaker ones may fail, this one does not. */
    private void noteWorkingPower(int dir, double power) {
        if (dir >= 0) {
            failedPowerPos = Math.min(failedPowerPos, 0.96 * power);
        } else {
            failedPowerNeg = Math.min(failedPowerNeg, 0.96 * power);
        }
    }

    /** The friction power of the moving turret for one direction, as measured so far. */
    private double glidePowerRaw(int dir) {
        double learned = dir >= 0 ? glidePowerPos : glidePowerNeg;
        return Double.isNaN(learned) ? kineticShare * learnedStartPower(dir) : learned;
    }

    /** The friction power the smooth law adds for one direction. */
    private double glidePower(int dir) {
        // Never more than a push from rest needs.
        return Math.min(glidePowerRaw(dir), learnedStartPower(dir));
    }

    private void setGlidePower(int dir, double value) {
        if (dir >= 0) {
            glidePowerPos = value;
        } else {
            glidePowerNeg = value;
        }
    }

    private static double clip(double value, double low, double high) {
        return value < low ? low : Math.min(value, high);
    }

    // =====================================================================================
    // For the owner
    // =====================================================================================

    /**
     * Forgets the motion (speeds, the push in progress) but keeps everything learned. Call
     * when the controller stops being used for a while: mode change, stop, fault.
     */
    public void reset() {
        running = false;
        phase = Phase.TRACK;
        still = false;
        lastPower = 0.0;
    }

    /** Forgets what was learned about this turret (push power, friction, band). */
    public void forgetLearning() {
        startPowerPos = Double.NaN;
        startPowerNeg = Double.NaN;
        startPosMeasured = false;
        startNegMeasured = false;
        startPosConfirmed = false;
        startNegConfirmed = false;
        failedPowerPos = 0.0;
        failedPowerNeg = 0.0;
        glidePowerPos = Double.NaN;
        glidePowerNeg = Double.NaN;
        glideSamples = 0;
        stepDeg = 0.3;
        reverseStepDeg = 0.0;
        twoStepRatio = 2.8;
        tolerance = Double.NaN;
        gainLearned = Double.NaN;
        gainSamples = 0;
        topSpeedLearned = Double.NaN;
        flickerDeg = 0.0;
        stalled = false;
    }

    /** How many numbers {@link #snapshot()} returns. */
    public static final int SNAPSHOT_LENGTH = 14;
    /** Where the flicker of the reading is in a snapshot. */
    private static final int SNAPSHOT_FLICKER = 11;

    /**
     * @return what was learned about this turret, as plain numbers, so that the owner can
     *         keep them (for the next OpMode, in a file) and give them back with
     *         {@link #restore}. Not-yet-learned values are NaN.
     */
    public double[] snapshot() {
        return new double[] {
                gainLearned, gainSamples, topSpeedLearned,
                startPosMeasured ? learnedStartPower(1) : Double.NaN, startNegMeasured ? learnedStartPower(-1) : Double.NaN,
                glidePowerPos, glidePowerNeg, stepDeg, reverseStepDeg, twoStepRatio, tolerance, flickerDeg,
                failedPowerPos, failedPowerNeg,
        };
    }

    /**
     * @return true if two snapshots differ by enough to be worth keeping the newer one: by
     *         more than 2 % in anything learned about the turret, or clearly in the flicker of
     *         the reading (which comes and goes with the flywheels)
     */
    public static boolean snapshotsDiffer(double[] values, double[] stored) {
        if (values == null || stored == null || stored.length != values.length) {
            return true;
        }
        for (int i = 0; i < values.length; i++) {
            boolean known = !Double.isNaN(values[i]);
            if (known != !Double.isNaN(stored[i])) {
                return true;
            }
            double change = known ? Math.abs(values[i] - stored[i]) : 0.0;
            if (change > (i == SNAPSHOT_FLICKER ? 0.03 : 0.02 * Math.max(Math.abs(stored[i]), 1e-6))) {
                return true;
            }
        }
        return false;
    }

    /**
     * Takes back what {@link #snapshot()} returned earlier. Call it after the tunables have
     * been set: every value is checked against them, and anything out of range is left as
     * not learned.
     *
     * @return false when the numbers are not a snapshot (nothing is changed then)
     */
    public boolean restore(double[] values) {
        if (values == null || values.length != SNAPSHOT_LENGTH) {
            return false;
        }
        forgetLearning();
        if (values[0] >= GAIN_MIN_SHARE * kV && values[0] <= GAIN_MAX_SHARE * kV && values[1] >= 1.0) {
            gainLearned = values[0];
            gainSamples = (int) Math.min(values[1], 1000.0);
        }
        if (values[2] >= 0.5 * maxSpeed && values[2] <= 1.3 * maxSpeed) {
            topSpeedLearned = values[2];
        }
        if (values[3] >= minStartPower && values[3] <= maxStartPower) {
            learnStartPower(1, values[3]);
        }
        if (values[4] >= minStartPower && values[4] <= maxStartPower) {
            learnStartPower(-1, values[4]);
        }
        if (values[5] > 0.0 && values[5] <= maxStartPower) {
            glidePowerPos = values[5];
            glideSamples = 6;
        }
        if (values[6] > 0.0 && values[6] <= maxStartPower) {
            glidePowerNeg = values[6];
            glideSamples = 6;
        }
        if (values[7] >= 0.02 && values[7] <= 4.0) {
            stepDeg = values[7];
        }
        if (values[8] >= 0.0 && values[8] <= 4.0) {
            reverseStepDeg = values[8];
        }
        if (values[9] >= 1.2 && values[9] <= 6.0) {
            twoStepRatio = values[9];
        }
        if (values[10] >= fineToleranceDeg && values[10] <= maxToleranceDeg) {
            tolerance = values[10];
        }
        if (values[SNAPSHOT_FLICKER] >= 0.0 && values[SNAPSHOT_FLICKER] <= FLICKER_MAX) {
            flickerDeg = values[SNAPSHOT_FLICKER];
        }
        if (values[12] > 0.0 && values[12] < maxStartPower) {
            failedPowerPos = values[12];
        }
        if (values[13] > 0.0 && values[13] < maxStartPower) {
            failedPowerNeg = values[13];
        }
        // A push power that was kept although it is more than the friction allows for, or
        // that has a failed push below it, was found to be needed.
        startPosConfirmed = failedPowerPos > 0.0 || startPosMeasured && startPowerPos > 1.02 * frictionBound(1);
        startNegConfirmed = failedPowerNeg > 0.0 || startNegMeasured && startPowerNeg > 1.02 * frictionBound(-1);
        return true;
    }

    /** @return true once anything about this turret has been measured (or given back with {@link #restore}) */
    public boolean hasLearned() {
        return gainSamples > 0 || startPosMeasured || startNegMeasured
                || !Double.isNaN(glidePowerPos) || !Double.isNaN(glidePowerNeg);
    }

    /** @return servo power per deg/s of turret speed: measured, or the tunable until then */
    public double getPowerPerSpeed() {
        return powerPerSpeed();
    }

    /** @return how many stretches of motion the servo gain has been measured from */
    public int getGainSamples() {
        return gainSamples;
    }

    /** @return the fastest the turret turns, deg/s: measured, or the tunable until then */
    public double getTopSpeed() {
        return topSpeed();
    }

    /** @return true while the turret is on target and left alone (no power) */
    public boolean isHolding() {
        return phase == Phase.HOLD;
    }

    /** @return true while the target counts as standing still */
    public boolean isTargetStill() {
        return still;
    }

    /**
     * @return true when a push that climbed to the highest push power allowed, and held it,
     *         did not move the turret: it is jammed, or the encoder is not counting
     */
    public boolean isStalled() {
        return stalled;
    }

    /** Clears {@link #isStalled()} so the controller tries again. */
    public void clearStall() {
        stalled = false;
    }

    /** @return the band (deg) the turret is stopped in right now; wider after overshoots */
    public double getToleranceDeg() {
        // Never finer than half the smallest step a push can make: correcting a smaller
        // error than that would only put the turret on the other side.
        double finest = Math.max(fineToleranceDeg, Math.min(0.5 * stepDeg, maxToleranceDeg));
        return Double.isNaN(tolerance) ? finest : Math.max(finest, tolerance);
    }

    /**
     * @return how far apart the readings of the angle are while the turret stands still, deg
     *         (0 = a steady reading; more with the flywheels running)
     */
    public double getFlickerDeg() {
        return flickerDeg;
    }

    /** @return turret speed measured from the encoder, deg/s */
    public double getTurretSpeed() {
        return turretSpeed;
    }

    /** @return speed of the wanted angle, deg/s */
    public double getTargetSpeed() {
        return targetSpeed;
    }

    /** @return the learned push power for one direction (+1 = angle up, -1 = angle down) */
    public double getStartPower(int dir) {
        return learnedStartPower(dir);
    }

    /** @return the measured friction power of the moving turret for one direction */
    public double getGlidePower(int dir) {
        return glidePower(dir);
    }

    /** @return loop time as measured, seconds */
    public double getLoopSeconds() {
        return loopSeconds;
    }

    /** @return what the controller is doing, for telemetry */
    public String getPhaseName() {
        switch (phase) {
            case HOLD:
                return "on target (no power)";
            case PUSH:
                return "push";
            case WAIT:
                return "waiting after a push";
            default:
                return still ? "closing in" : "following";
        }
    }

    /** @return the power returned by the last {@link #update} */
    public double getLastPower() {
        return lastPower;
    }
}
