package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.tuning.IntakeFullTuning;
import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * Tells when the intake is full (4 balls on board) from the current the intake motor pulls.
 * It only does math: the OpMode reads the current, passes it in every loop, and buzzes the
 * controllers when {@link #update(boolean, double)} returns true.
 *
 * <p>Why the current shows it. A motor pulls more current the harder it has to work. While
 * balls can still move on, the intake spins freely and pulls little, and a ball squeezing
 * through raises the current only for a moment. With 4 balls on board the last one cannot
 * move on, so the motor strains against it for as long as the intake runs: it slows down, and
 * its current goes up and stays up. So the intake counts as full once the current has been
 * at or above {@link RobotConstants.Intake#FULL_CURRENT_AMPS} for
 * {@link RobotConstants.Intake#FULL_HOLD_MS} without a break.
 *
 * <p>It cannot count balls. Anything else that holds the intake back for that long, such as
 * a ball stuck in the rollers, reads as full too.
 *
 * <p>The values are read from {@link RobotConstants.Intake} on every loop, so Panels edits
 * apply right away.
 */
public class IntakeFullDetector {

    /**
     * How quickly the smoothed current follows the measured one, in seconds. Long enough to
     * hide the jitter between single readings, short next to FULL_HOLD_MS.
     */
    private static final double SMOOTHING_SECONDS = 0.06;

    /**
     * Once full, the intake stays full until the current is below this fraction of
     * FULL_CURRENT_AMPS. Without that gap, a current sitting right at the level would switch
     * full off and on, and buzz again each time.
     */
    private static final double RELEASE_FRACTION = 0.8;

    /**
     * The most time one loop may add to the timers, in seconds. After a stalled loop the
     * current is only known at the two ends of the gap, not in between.
     */
    private static final double MAX_STEP_SECONDS = 0.1;

    /** True while the intake is pulling in and its current is being watched. */
    private boolean watching;
    private boolean full;
    /** Smoothed intake current, amps. */
    private double amps;
    /** Time since the intake started pulling in. */
    private double runSeconds;
    /** True if the last reading was at or above the full level. */
    private boolean high;
    /** How long the current has been at or above the full level without a break. */
    private double highSeconds;
    private double highestAmps;
    private double longestHighSeconds;
    private long previousNanos;

    /**
     * Call once per loop.
     *
     * @param pullingIn    true while the intake is pulling balls in against the closed gate.
     *                     False (stopped, reversing, or feeding a shot) forgets everything,
     *                     so the next time it pulls in starts fresh
     * @param measuredAmps intake motor current right now, in amps; not used while
     *                     {@code pullingIn} is false
     * @return true on the one loop where the intake becomes full: the moment to buzz
     */
    public boolean update(boolean pullingIn, double measuredAmps) {
        long now = System.nanoTime();
        double dtSeconds = (now - previousNanos) / 1e9;
        previousNanos = now;
        return update(pullingIn, measuredAmps, dtSeconds);
    }

    /** {@link #update(boolean, double)} with the loop time passed in. */
    public boolean update(boolean pullingIn, double measuredAmps, double dtSeconds) {
        return update(pullingIn, measuredAmps, dtSeconds,
                RobotConstants.Intake.FULL_CURRENT_AMPS,
                RobotConstants.Intake.FULL_HOLD_MS,
                RobotConstants.Intake.FULL_STARTUP_IGNORE_MS);
    }

    /**
     * {@link #update(boolean, double, double)} with the three settings passed in instead of
     * read from {@link RobotConstants.Intake}. {@link IntakeFullTuning} uses it to try out
     * settings on recorded currents.
     *
     * @param level           current, in amps, that counts as full (FULL_CURRENT_AMPS)
     * @param holdMs          time the current must stay at the level (FULL_HOLD_MS)
     * @param startupIgnoreMs time after the start that does not count (FULL_STARTUP_IGNORE_MS)
     */
    public boolean update(boolean pullingIn, double measuredAmps, double dtSeconds,
                   double level, double holdMs, double startupIgnoreMs) {
        if (!pullingIn) {
            watching = false;
            full = false;
            return false;
        }
        // A reading that is not a number counts as no current, so it can never cause a buzz.
        if (Double.isNaN(measuredAmps) || Double.isInfinite(measuredAmps)) {
            measuredAmps = 0.0;
        }
        if (!watching) {
            // First loop of a run: start from this reading. The loop time passed in is from
            // before the intake started, so it does not count.
            watching = true;
            full = false;
            amps = measuredAmps;
            runSeconds = 0.0;
            high = false;
            highSeconds = 0.0;
            highestAmps = 0.0;
            longestHighSeconds = 0.0;
            return false;
        }

        double dt = dtSeconds > 0.0 ? Math.min(dtSeconds, MAX_STEP_SECONDS) : 0.0;
        runSeconds += dt;
        // Move the smoothed current toward the new reading, further the longer the loop took.
        amps += (measuredAmps - amps) * (1.0 - Math.exp(-dt / SMOOTHING_SECONDS));

        if (runSeconds * 1000.0 < startupIgnoreMs || !(level > 0.0)) {
            // The motor is still getting up to speed (or the level is not a usable number):
            // nothing counts yet.
            high = false;
            highSeconds = 0.0;
            full = false;
            return false;
        }

        highestAmps = Math.max(highestAmps, amps);
        boolean wasFull = full;
        if (amps >= level) {
            // The time at the level starts with the first high reading: only the time
            // between two high readings counts.
            highSeconds = high ? highSeconds + dt : 0.0;
            high = true;
            longestHighSeconds = Math.max(longestHighSeconds, highSeconds);
            if (highSeconds * 1000.0 >= holdMs) {
                full = true;
            }
        } else {
            // A break: the hold time starts over.
            high = false;
            highSeconds = 0.0;
            if (amps < level * RELEASE_FRACTION) {
                full = false;
            }
        }
        return full && !wasFull;
    }

    /** @return true while the intake is pulling in and counts as full */
    public boolean isFull() {
        return full;
    }

    /** @return true while the intake is pulling in and its current is being watched */
    public boolean isWatching() {
        return watching;
    }

    /**
     * @return smoothed intake current in amps, the number that is compared with
     *         FULL_CURRENT_AMPS. After the intake stops it keeps its last value.
     */
    public double getAmps() {
        return amps;
    }

    /**
     * @return highest smoothed current, in amps, since the intake last started pulling in,
     *         not counting the start-up burst (FULL_STARTUP_IGNORE_MS)
     */
    public double getHighestAmps() {
        return highestAmps;
    }

    /**
     * @return longest time, in milliseconds, the current stayed at or above
     *         FULL_CURRENT_AMPS without a break since the intake last started pulling in.
     *         The intake counts as full when this reaches FULL_HOLD_MS.
     */
    public double getLongestHighMs() {
        return longestHighSeconds * 1000.0;
    }
}
