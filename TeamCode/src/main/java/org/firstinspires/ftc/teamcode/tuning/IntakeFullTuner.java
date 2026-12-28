package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.misc.ToggleButton;

/**
 * Measures the intake motor current with 0, 1, 2, 3 and 4 balls on board and works out the
 * intake-full settings from it ({@link RobotConstants.Intake#FULL_CURRENT_AMPS},
 * {@link RobotConstants.Intake#FULL_HOLD_MS},
 * {@link RobotConstants.Intake#FULL_STARTUP_IGNORE_MS}), so they do not have to be found by
 * reading numbers off the screen in Main TeleOp.
 *
 * <p>How to use it, with the robot standing still and Gamepad 1:
 * <ol>
 *    <li>Empty robot. Press Cross: the intake runs by itself for {@link #RUN_SECONDS} and
 *        stops.</li>
 *    <li>Put one ball touching the intake and press Cross. Repeat for balls 2, 3 and 4.
 *        The 4th ball cannot move on, so the intake strains against it for the whole run:
 *        that is the current the robot has to recognise.</li>
 *    <li>The screen shows the three values and what they were measured from. R1 puts them
 *        to use at once; type them into {@code RobotConstants.java} to keep them.</li>
 *    <li>For a better result take all balls out and do the five runs again: every run
 *        counts.</li>
 * </ol>
 *
 * <p>The gate stays closed and the flywheels stay off. The math is in
 * {@link IntakeFullTuning}.
 */
@TeleOp(name = "Test: Intake Full Tuner", group = RobotConstants.OpModeGroups.TEST)
public class IntakeFullTuner extends OpMode {

    /** How long the intake runs each time Cross is pressed, in seconds. */
    private static final double RUN_SECONDS = 3.0;

    private IntakeSubsystem intake;
    private final List<IntakeFullTuning.Run> runs = new ArrayList<>();
    /** What each run looked like, same order as {@link #runs}. */
    private final List<IntakeFullTuning.Summary> summaries = new ArrayList<>();
    /** The run being recorded right now, or null. */
    private IntakeFullTuning.Run active;
    private final ElapsedTime runTimer = new ElapsedTime();
    private double liveAmps;
    /** Run the transfer together with the intake, the way the autonomous programs do. */
    private boolean transferWithIntake = true;
    private IntakeFullTuning.Result result;
    private boolean applied;
    /** True while a Cross press does not count because it was part of pairing (Options + Cross). */
    private boolean crossBlocked;

    private final ToggleButton startButton = new ToggleButton();
    private final ToggleButton deleteLastButton = new ToggleButton();
    private final ToggleButton deleteAllButton = new ToggleButton();
    private final ToggleButton transferButton = new ToggleButton();
    private final ToggleButton applyButton = new ToggleButton();

    @Override
    public void init() {
        intake = new IntakeSubsystem(hardwareMap);
        // Only to close the gate, which its constructor does. It is never updated, so the
        // flywheels stay off.
        new OuttakeSubsystem(hardwareMap);
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("Intake Full Tuner: measures the intake current with 0 to 4 balls.");
        telemetry.addLine("Robot standing still, EMPTY, 4 balls ready next to it. Then press Play.");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (active != null) {
            record();
        } else {
            readButtons();
            intake.update();
        }
        writeTelemetry();
    }

    @Override
    public void stop() {
        if (intake != null) {
            intake.stop();
            intake.update();
        }
    }

    /** One loop of a run: keep the intake on and store the current. */
    private void record() {
        intake.intake();
        if (transferWithIntake) {
            intake.transfer();
        }
        // Power first, then the reading, the same order as Main TeleOp.
        intake.update();
        if (active.size() == 0) {
            runTimer.reset();
        }
        // Scaled to the reference voltage, the same reading Main TeleOp uses.
        liveAmps = intake.getIntakeCurrentAmpsCompensated();
        active.add(runTimer.seconds(), liveAmps);

        if (gamepad1.circle) {
            // Cancelled: the run is thrown away.
            active = null;
            intake.stop();
            intake.update();
            // The same press must not also delete the run before it.
            deleteLastButton.update(true);
        } else if (runTimer.seconds() >= RUN_SECONDS) {
            runs.add(active);
            active = null;
            intake.stop();
            intake.update();
            analyze();
        }
    }

    /** Buttons while no run is being recorded. */
    private void readButtons() {
        if (gamepad1.triangle) {
            intake.reverse();
            intake.reverseTransfer();
        } else {
            intake.stop();
        }

        // Pairing a controller is Options + Cross: that Cross must not start a run.
        if (!gamepad1.cross) {
            crossBlocked = false;
        } else if (gamepad1.start) {
            crossBlocked = true;
        }
        if (startButton.update(gamepad1.cross && !crossBlocked) && !gamepad1.triangle) {
            active = new IntakeFullTuning.Run(nextBalls());
            return;
        }
        if (deleteLastButton.update(gamepad1.circle) && !runs.isEmpty()) {
            runs.remove(runs.size() - 1);
            analyze();
        }
        if (deleteAllButton.update(gamepad1.back)) {
            runs.clear();
            analyze();
        }
        if (transferButton.update(gamepad1.square)) {
            // Runs made the other way cannot be mixed with new ones.
            transferWithIntake = !transferWithIntake;
            runs.clear();
            analyze();
        }
        if (applyButton.update(gamepad1.right_bumper) && result != null && result.usable) {
            RobotConstants.Intake.FULL_CURRENT_AMPS = result.currentAmps;
            RobotConstants.Intake.FULL_HOLD_MS = result.holdMs;
            RobotConstants.Intake.FULL_STARTUP_IGNORE_MS = result.startupIgnoreMs;
            applied = true;
        }
    }

    /** Works the result out again. Call whenever the list of runs changed. */
    private void analyze() {
        summaries.clear();
        for (IntakeFullTuning.Run run : runs) {
            summaries.add(IntakeFullTuning.summarize(run));
        }
        result = runs.isEmpty() ? null : IntakeFullTuning.analyze(runs);
        applied = false;
    }

    /** @return balls on board at the end of the next run: 0, 1, 2, 3, 4, then 0 again */
    private int nextBalls() {
        return runs.size() % (IntakeFullTuning.FULL_BALLS + 1);
    }

    private void writeTelemetry() {
        telemetry.addData("Transfer runs with the intake", "%s (Square changes it and deletes the runs)."
                        + " Set it the way you intake in a match",
                transferWithIntake ? "YES" : "NO");

        if (active != null) {
            telemetry.addData("RECORDING", "run with %d ball(s): %.1f s left, %.2f A",
                    active.balls, Math.max(0.0, RUN_SECONDS - runTimer.seconds()), liveAmps);
            telemetry.addLine("Do not touch the robot. Circle = cancel this run.");
        } else {
            int balls = nextBalls();
            if (balls == 0 && !runs.isEmpty()) {
                telemetry.addLine("ROUND DONE. For one more round take ALL balls out"
                        + " (Triangle hold = push them out), then:");
            }
            if (balls == 0) {
                telemetry.addLine("NEXT: robot EMPTY, no ball near the intake. Press Cross.");
            } else if (balls < IntakeFullTuning.FULL_BALLS) {
                telemetry.addLine("NEXT: " + (balls - 1) + " ball(s) inside. Put ONE more ball"
                        + " TOUCHING the intake, then press Cross.");
            } else {
                telemetry.addLine("NEXT: 3 balls inside. Put the 4th ball TOUCHING the intake,"
                        + " then press Cross. The intake strains for " + (int) RUN_SECONDS + " s: that is the test.");
            }
            telemetry.addLine("Cross = run the intake " + (int) RUN_SECONDS + " s  |  Circle = delete the last run"
                    + "  |  Back/Share = delete all runs  |  Triangle hold = reverse");
        }

        for (int i = 0; i < runs.size(); i++) {
            IntakeFullTuning.Run run = runs.get(i);
            IntakeFullTuning.Summary s = summaries.get(i);
            telemetry.addData("Run " + (i + 1), "%d ball(s): settled %.2f A (%.2f to %.2f), peak %.2f A",
                    run.balls, s.settledAmps, s.settledLowAmps, s.settledHighAmps, s.peakAmps);
        }

        if (result == null) {
            telemetry.addLine("RESULT: none yet. It appears after the 4-ball run.");
        } else if (!result.usable) {
            telemetry.addLine("RESULT: " + result.problem);
        } else {
            telemetry.addLine("RESULT, for RobotConstants.java, class Intake:");
            telemetry.addData("  FULL_CURRENT_AMPS", "%.2f (now %.2f). 3 or fewer balls: up to %.2f A,"
                            + " 4 balls: %.2f A or more",
                    result.currentAmps, RobotConstants.Intake.FULL_CURRENT_AMPS,
                    result.notFullAmps, result.fullAmps);
            telemetry.addData("  FULL_HOLD_MS", "%.0f (now %.0f). Longest ball passing: %.0f ms",
                    result.holdMs, RobotConstants.Intake.FULL_HOLD_MS, result.longestPassMs);
            telemetry.addData("  FULL_STARTUP_IGNORE_MS", "%.0f (now %.0f). Start-up burst: %.0f ms",
                    result.startupIgnoreMs, RobotConstants.Intake.FULL_STARTUP_IGNORE_MS,
                    result.startBurstMs);
            telemetry.addLine(String.format("  Checked on all %d runs: only the 4-ball runs count as full,"
                    + " at most %.0f ms after the intake started.", runs.size(), result.detectMs));
            if (result.note != null) {
                telemetry.addLine("  NOTE: " + result.note);
            }
            telemetry.addLine(applied
                    ? "  IN USE NOW, until the robot app restarts. Type them into RobotConstants.java to keep them."
                    : "  R1 = use these values now. To keep them, type them into RobotConstants.java.");
        }
        telemetry.update();
    }
}
