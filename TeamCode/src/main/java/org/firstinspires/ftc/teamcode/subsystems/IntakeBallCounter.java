package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * Counts the balls the intake pulls in, from the intake motor current, and tells when the
 * robot is full ({@link RobotConstants.Intake#FULL_BALL_COUNT} balls). It only does math:
 * the OpMode reads the current, passes it in every loop, and buzzes / locks the intake when
 * {@link #update(boolean, double)} returns true.
 *
 * <p>How. Every ball that goes in makes the intake motor work harder for a moment, so its
 * current makes a short bump. This class keeps track of the intake's normal current (the
 * "baseline", which follows the motor as it warms up and as balls sit against the rollers)
 * and counts one ball for every bump of at least {@link RobotConstants.Intake#BALL_RISE_AMPS}
 * above it. Because it compares with the intake's own current and not with a fixed number of
 * amps, a small bump still counts.
 *
 * <p>The count is KEPT when the intake button is let go (the balls are still in the robot).
 * It goes back to 0 only through {@link #reset()}: TeleOp does that when a shot starts or the
 * gate is opened by hand.
 *
 * <p>Backup: a bump that does not end within {@link RobotConstants.Intake#BALL_STUCK_MS}
 * means the last ball cannot move on, so the robot counts as full even if a ball was missed.
 *
 * <p>The values are read from {@link RobotConstants.Intake} on every loop, so Panels edits
 * apply right away.
 */
public class IntakeBallCounter {

    /** Smoothing of the measured current, seconds. Hides the jitter between readings. */
    private static final double SMOOTHING_SECONDS = 0.03;
    /** How slowly the baseline follows a current that is higher than it, seconds. */
    private static final double BASELINE_UP_SECONDS = 1.5;
    /** How quickly the baseline follows a current that is lower than it, seconds. */
    private static final double BASELINE_DOWN_SECONDS = 0.2;
    /** A bump is over when the current is back below this fraction of BALL_RISE_AMPS. */
    private static final double BUMP_END_FRACTION = 0.5;
    /** The most time one loop may add, seconds (a stalled loop says nothing in between). */
    private static final double MAX_STEP_SECONDS = 0.1;
    /** How many recent bumps are kept for the Driver Station. */
    private static final int HISTORY = 6;

    private int count;
    private boolean full;
    private boolean stuck;

    private boolean watching;
    private boolean baselineReady;
    private double runSeconds;
    private double amps;
    private double baseline;

    private boolean inBump;
    private boolean bumpCounted;
    private double bumpSeconds;
    private double bumpPeakRise;
    /** Time since the last bump ended. Starts large so the first bump is never blocked. */
    private double sinceBumpSeconds = 1e9;

    private final String[] history = new String[HISTORY];
    private int historySize;
    private double biggestIgnoredRise;
    private long previousNanos = System.nanoTime();

    /**
     * Call once per loop.
     *
     * @param pullingIn    true while the intake is pulling balls in against the closed gate.
     *                     False (stopped, reversing, feeding a shot) pauses the counting; the
     *                     count is kept
     * @param measuredAmps intake motor current right now, in amps; not used while
     *                     {@code pullingIn} is false
     * @return true on the one loop where the robot becomes full: the moment to buzz
     */
    public boolean update(boolean pullingIn, double measuredAmps) {
        long now = System.nanoTime();
        double dt = (now - previousNanos) / 1e9;
        previousNanos = now;
        return update(pullingIn, measuredAmps, dt);
    }

    /** {@link #update(boolean, double)} with the loop time passed in (for tests). */
    boolean update(boolean pullingIn, double measuredAmps, double dtSeconds) {
        if (!pullingIn) {
            endRun();
            return false;
        }
        if (Double.isNaN(measuredAmps) || Double.isInfinite(measuredAmps)) {
            measuredAmps = 0.0;
        }
        if (!watching) {
            // First loop of a run: the loop time passed in is from before the intake started.
            watching = true;
            baselineReady = false;
            runSeconds = 0.0;
            amps = measuredAmps;
            inBump = false;
            return false;
        }
        double dt = dtSeconds > 0.0 ? Math.min(dtSeconds, MAX_STEP_SECONDS) : 0.0;
        runSeconds += dt;
        sinceBumpSeconds += dt;
        amps += (measuredAmps - amps) * (1.0 - Math.exp(-dt / SMOOTHING_SECONDS));

        if (runSeconds * 1000.0 < RobotConstants.Intake.BALL_STARTUP_IGNORE_MS) {
            // The motor is still getting up to speed: its start-up burst is not a ball.
            return false;
        }
        if (!baselineReady) {
            baselineReady = true;
            baseline = amps;
        }

        double riseLevel = Math.max(0.01, RobotConstants.Intake.BALL_RISE_AMPS);
        double rise = amps - baseline;
        boolean wasFull = full;

        if (!inBump) {
            if (rise >= riseLevel
                    && sinceBumpSeconds * 1000.0 >= RobotConstants.Intake.BALL_GAP_MS) {
                inBump = true;
                bumpCounted = false;
                bumpSeconds = 0.0;
                bumpPeakRise = rise;
            } else {
                // Below the level, or too soon after the last bump (the same ball).
                biggestIgnoredRise = Math.max(biggestIgnoredRise, rise);
                // Follow the intake's normal current: up slowly (so a bump does not drag it
                // up), down quickly.
                double tau = rise > 0.0 ? BASELINE_UP_SECONDS : BASELINE_DOWN_SECONDS;
                baseline += (amps - baseline) * (1.0 - Math.exp(-dt / tau));
            }
        }
        if (inBump) {
            bumpSeconds += dt;
            bumpPeakRise = Math.max(bumpPeakRise, rise);
            if (!bumpCounted && bumpSeconds * 1000.0 >= RobotConstants.Intake.BALL_MIN_MS) {
                bumpCounted = true;
                count++;
            }
            if (bumpCounted && bumpSeconds * 1000.0 >= RobotConstants.Intake.BALL_STUCK_MS) {
                // The current stays up: the last ball cannot move on.
                stuck = true;
            }
            if (rise < riseLevel * BUMP_END_FRACTION) {
                endBump();
            }
        }

        full = stuck || count >= RobotConstants.Intake.FULL_BALL_COUNT;
        return full && !wasFull;
    }

    private void endRun() {
        if (inBump) {
            endBump();
        }
        watching = false;
    }

    private void endBump() {
        inBump = false;
        sinceBumpSeconds = 0.0;
        String entry = String.format("%s+%.2fA/%.0fms", bumpCounted ? "" : "(not counted) ",
                bumpPeakRise, bumpSeconds * 1000.0);
        System.arraycopy(history, 0, history, 1, HISTORY - 1);
        history[0] = entry;
        historySize = Math.min(HISTORY, historySize + 1);
    }

    /** All balls have left (shot, or gate opened by hand): count from 0 again. */
    public void reset() {
        count = 0;
        full = false;
        stuck = false;
        biggestIgnoredRise = 0.0;
    }

    /**
     * Sets the count, for example after the intake was reversed and balls went back out.
     * The robot is no longer full unless the new count says so.
     */
    public void setCount(int balls) {
        count = Math.max(0, balls);
        stuck = false;
        full = count >= RobotConstants.Intake.FULL_BALL_COUNT;
    }

    /** @return balls counted since the last {@link #reset()} */
    public int getCount() {
        return count;
    }

    /** @return true once the robot counts as full, until {@link #reset()} or {@link #setCount} */
    public boolean isFull() {
        return full;
    }

    /** @return true if full came from a current that stayed up, not from the count */
    public boolean isFullFromStuckBall() {
        return stuck && count < RobotConstants.Intake.FULL_BALL_COUNT;
    }

    public boolean isWatching() {
        return watching;
    }

    /** @return smoothed intake current, amps */
    public double getAmps() {
        return amps;
    }

    /** @return the intake's normal current the bumps are measured from, amps */
    public double getBaselineAmps() {
        return baseline;
    }

    /** @return true while a bump is going on */
    public boolean isInBump() {
        return inBump;
    }

    /**
     * @return the biggest rise above the baseline that did NOT start a bump since the last
     *         reset, amps. A ball that was missed shows up here: if this is just under
     *         BALL_RISE_AMPS while a ball went in, lower BALL_RISE_AMPS.
     */
    public double getBiggestIgnoredRise() {
        return biggestIgnoredRise;
    }

    /** @return the last few bumps, newest first: peak rise above the baseline and length */
    public String getRecentBumps() {
        if (historySize == 0) {
            return "none yet";
        }
        StringBuilder text = new StringBuilder();
        for (int i = 0; i < historySize; i++) {
            if (i > 0) {
                text.append(", ");
            }
            text.append(history[i]);
        }
        return text.toString();
    }
}
