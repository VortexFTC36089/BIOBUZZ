package org.firstinspires.ftc.teamcode.tuning;

import java.util.List;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeFullDetector;

/**
 * Works out the intake-full settings ({@link RobotConstants.Intake#FULL_CURRENT_AMPS},
 * {@link RobotConstants.Intake#FULL_HOLD_MS} and
 * {@link RobotConstants.Intake#FULL_STARTUP_IGNORE_MS}) from recorded intake currents.
 * It only does math: {@link IntakeFullTuner} records the runs on the robot and shows the
 * result.
 *
 * <p>A run is the intake current from the moment the intake starts until it stops, with a
 * known number of balls on board at the end: 0 (empty robot), 1, 2, 3 or 4 (full).
 * The settings must make {@link IntakeFullDetector} report full in every 4-ball run and in
 * no other run:
 * <ol>
 *    <li>The current level goes halfway between the highest settled current with 3 or
 *        fewer balls and the lowest settled current with 4.</li>
 *    <li>The start-up time covers the burst of current in the empty run.</li>
 *    <li>The hold time is longer than the longest time a passing ball kept the current
 *        above the level.</li>
 * </ol>
 * The result is then checked by running the real detector over every recorded run.
 */
public final class IntakeFullTuning {

    /** Balls on board when the intake is full. */
    public static final int FULL_BALLS = 4;

    /** The last part of a run, from this fraction of its length on, counts as settled. */
    private static final double SETTLED_FROM = 0.6;
    /**
     * The settled current with 4 balls must be at least this much above the settled
     * current with 3, in amps and as a ratio. Below that the two cannot be told apart
     * reliably.
     */
    private static final double MIN_GAP_AMPS = 0.4;
    private static final double MIN_GAP_RATIO = 1.15;
    /** Smallest values suggested, so a single noisy reading can never count as full. */
    private static final double MIN_HOLD_MS = 150.0;
    private static final double MIN_STARTUP_IGNORE_MS = 200.0;

    private IntakeFullTuning() {
    }

    /** The intake current of one run, sample by sample. */
    public static final class Run {
        /** Balls on board at the end of the run, 0 to 4. */
        public final int balls;
        private double[] seconds = new double[512];
        private double[] amps = new double[512];
        private int count;

        public Run(int balls) {
            this.balls = balls;
        }

        /**
         * @param secondsSinceStart time since the intake started
         * @param measuredAmps      intake motor current at that time
         */
        public void add(double secondsSinceStart, double measuredAmps) {
            if (count == seconds.length) {
                seconds = java.util.Arrays.copyOf(seconds, count * 2);
                amps = java.util.Arrays.copyOf(amps, count * 2);
            }
            seconds[count] = secondsSinceStart;
            amps[count] = measuredAmps;
            count++;
        }

        public int size() {
            return count;
        }

        /** @return length of the run in seconds */
        public double durationSeconds() {
            return count == 0 ? 0.0 : seconds[count - 1];
        }
    }

    /** What one run looked like, for the Driver Station. */
    public static final class Summary {
        /** Lowest, average and highest smoothed current in the settled part, amps. */
        public double settledLowAmps;
        public double settledAmps;
        public double settledHighAmps;
        /** Highest smoothed current of the whole run, amps. */
        public double peakAmps;
    }

    /** The settings worked out from the runs. */
    public static final class Result {
        /** True if the three values below can be used. */
        public boolean usable;
        /** Why the values cannot be used, or null. */
        public String problem;
        /** Something to know that does not stop the values being used, or null. */
        public String note;
        /** Highest settled current with 3 or fewer balls, amps. */
        public double notFullAmps;
        /** Lowest settled current with 4 balls, amps. */
        public double fullAmps;
        /** Value for FULL_CURRENT_AMPS. */
        public double currentAmps;
        /** Value for FULL_HOLD_MS. */
        public double holdMs;
        /** Value for FULL_STARTUP_IGNORE_MS. */
        public double startupIgnoreMs;
        /** How long the start-up burst stayed at or above the level in the empty runs, ms. */
        public double startBurstMs;
        /** Longest time a run with 3 or fewer balls stayed at or above the level, ms. */
        public double longestPassMs;
        /** Latest time after the intake started at which a 4-ball run is reported full, ms. */
        public double detectMs;
    }

    /**
     * @param run a recorded run
     * @return the run's current after the same smoothing {@link IntakeFullDetector} uses
     */
    static double[] smoothed(Run run) {
        IntakeFullDetector detector = new IntakeFullDetector();
        double[] out = new double[run.count];
        for (int i = 0; i < run.count; i++) {
            detector.update(true, run.amps[i], stepSeconds(run, i),
                    Double.MAX_VALUE, Double.MAX_VALUE, 0.0);
            out[i] = detector.getAmps();
        }
        return out;
    }

    private static double stepSeconds(Run run, int i) {
        return i == 0 ? 0.0 : run.seconds[i] - run.seconds[i - 1];
    }

    /** @return the numbers shown for one run */
    public static Summary summarize(Run run) {
        Summary s = new Summary();
        if (run.count == 0) {
            return s;
        }
        double[] smooth = smoothed(run);
        double settledFrom = run.durationSeconds() * SETTLED_FROM;
        double low = Double.MAX_VALUE;
        double high = 0.0;
        double sum = 0.0;
        int n = 0;
        for (int i = 0; i < run.count; i++) {
            s.peakAmps = Math.max(s.peakAmps, smooth[i]);
            // The last sample always counts, so a run is never without a settled part.
            if (run.seconds[i] >= settledFrom || i == run.count - 1) {
                low = Math.min(low, smooth[i]);
                high = Math.max(high, smooth[i]);
                sum += smooth[i];
                n++;
            }
        }
        s.settledLowAmps = low;
        s.settledHighAmps = high;
        s.settledAmps = sum / n;
        return s;
    }

    /** What the real detector does with one run and one set of settings. */
    private static final class Replay {
        boolean full;
        double fullAtMs;
        double longestHighMs;
    }

    private static Replay replay(Run run, double level, double holdMs, double startupIgnoreMs) {
        IntakeFullDetector detector = new IntakeFullDetector();
        Replay r = new Replay();
        for (int i = 0; i < run.count; i++) {
            boolean becameFull = detector.update(true, run.amps[i], stepSeconds(run, i),
                    level, holdMs, startupIgnoreMs);
            if (becameFull && !r.full) {
                r.full = true;
                r.fullAtMs = run.seconds[i] * 1000.0;
            }
        }
        r.longestHighMs = detector.getLongestHighMs();
        return r;
    }

    /**
     * @param runs all recorded runs, in any order
     * @return the settings for the detector, or the reason there are none yet
     */
    public static Result analyze(List<Run> runs) {
        Result result = new Result();

        boolean haveThree = false;
        boolean haveFull = false;
        boolean haveEmpty = false;
        double notFull = 0.0;
        double full = Double.MAX_VALUE;
        for (Run run : runs) {
            if (run.count == 0) {
                continue;
            }
            Summary s = summarize(run);
            if (run.balls >= FULL_BALLS) {
                haveFull = true;
                full = Math.min(full, s.settledLowAmps);
            } else {
                haveThree |= run.balls == FULL_BALLS - 1;
                haveEmpty |= run.balls == 0;
                notFull = Math.max(notFull, s.settledHighAmps);
            }
        }
        if (!haveThree || !haveFull) {
            result.problem = "Not enough runs yet: a run with 3 balls and a run with 4 balls are needed.";
            return result;
        }
        result.notFullAmps = notFull;
        result.fullAmps = full;
        if (full < 0.05) {
            result.problem = "The hub reported no current with 4 balls on board."
                    + " Check that the intake motor is the one named '" + RobotConstants.Intake.MOTOR + "'.";
            return result;
        }
        if (full - notFull < MIN_GAP_AMPS || full < notFull * MIN_GAP_RATIO) {
            result.problem = String.format(
                    "CANNOT TELL 4 BALLS FROM 3: the current is up to %.2f A with 3 or fewer balls"
                            + " and only %.2f A with 4. The 4th ball does not strain the intake"
                            + " enough. Set Intake.FULL_BUZZ_ENABLED = false.",
                    notFull, full);
            return result;
        }

        // 1. The level: halfway, to the nearest 0.05 A.
        double level = Math.round((notFull + full) / 2.0 * 20.0) / 20.0;
        result.currentAmps = level;

        // 2. Start-up: how long the burst stayed at the level with no ball in the way.
        if (haveEmpty) {
            for (Run run : runs) {
                if (run.balls == 0) {
                    double[] smooth = smoothed(run);
                    for (int i = 0; i < run.count; i++) {
                        if (smooth[i] >= level) {
                            result.startBurstMs = Math.max(result.startBurstMs, run.seconds[i] * 1000.0);
                        }
                    }
                }
            }
            result.startupIgnoreMs = Math.max(MIN_STARTUP_IGNORE_MS,
                    roundUpTo50(result.startBurstMs * 1.5 + 100.0));
        } else {
            result.startupIgnoreMs = RobotConstants.Intake.FULL_STARTUP_IGNORE_MS;
            result.note = "No run with an empty robot, so FULL_STARTUP_IGNORE_MS is left as it is.";
        }

        // 3. Hold: longer than any ball passing through kept the current at the level.
        for (Run run : runs) {
            if (run.balls < FULL_BALLS) {
                result.longestPassMs = Math.max(result.longestPassMs,
                        replay(run, level, Double.MAX_VALUE, result.startupIgnoreMs).longestHighMs);
            }
        }
        result.holdMs = Math.max(MIN_HOLD_MS, roundUpTo50(result.longestPassMs * 1.5 + 100.0));

        // 4. Check with the real detector: full in every 4-ball run, in no other run.
        for (Run run : runs) {
            if (run.count == 0) {
                continue;
            }
            Replay r = replay(run, level, result.holdMs, result.startupIgnoreMs);
            if (run.balls >= FULL_BALLS) {
                if (!r.full) {
                    result.problem = String.format(
                            "A 4-ball run would not be reported full: its current stayed at %.2f A"
                                    + " or more for only %.0f ms, and %.0f ms is needed to tell it"
                                    + " from a ball passing through. Record the runs again.",
                            level, r.longestHighMs, result.holdMs);
                    return result;
                }
                result.detectMs = Math.max(result.detectMs, r.fullAtMs);
            } else if (r.full) {
                result.problem = "A run with " + run.balls + " balls would be reported full."
                        + " Record the runs again.";
                return result;
            }
        }
        result.usable = true;
        return result;
    }

    private static double roundUpTo50(double ms) {
        return Math.ceil(ms / 50.0) * 50.0;
    }
}
