package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Measures the shooting spots of {@link ShooterSettings}: the flywheel RPM, the turret
 * direction and the chassis heading that score at each spot. For every spot it shows the
 * finished line to copy into {@code ShooterSettings.java}.
 *
 * <p>It is {@link MainTeleOp} with the flywheels held at an RPM you change from Gamepad 1.
 * Driving, intake, shooting and the turret work as in Main TeleOp. These Gamepad 1 buttons
 * have a tuning job here instead of their Main TeleOp job:
 * <ul>
 *   <li>Dpad Up / Down = RPM +5 / -5, Dpad Right / Left = RPM +25 / -25</li>
 *   <li>R3 (press the right stick) = start from the RPM the table gives here now</li>
 *   <li>Square = this RPM is the LOWEST that scores, Circle = this RPM is the HIGHEST</li>
 *   <li>R1 = SAVE the spot</li>
 *   <li>L3 + R3 together (press both sticks) = FORGET what is saved for the nearest spot</li>
 * </ul>
 *
 * <p>How to measure one spot (the spots are listed in {@link #POINTS}):
 * <ol>
 *   <li>Drive to the spot. The top of the screen says which spot is nearest and how far
 *       away the robot is. Face the heading it gives.</li>
 *   <li>Turret: let it track the hive (Gamepad 2 Dpad Down). If the balls go left or right
 *       of the middle, move it by hand with Gamepad 2 Dpad Left / Right until they go in
 *       the middle.</li>
 *   <li>Shoot full volleys (Gamepad 2 R1). Lower the RPM until a ball misses short, go back
 *       up to where they all score and press Square. Raise the RPM until a ball misses
 *       long, go back down to where they all score and press Circle.</li>
 *   <li>Press R1. The spot is saved with the middle of those two RPMs, the place of the
 *       robot and the direction the turret points. Measuring the lowest and highest again
 *       and pressing R1 again saves the AVERAGE of the measurements, which is more accurate
 *       than one.</li>
 *   <li>Without the turret: press Gamepad 2 Dpad Up (turret straight ahead), turn the robot
 *       until the balls go in the middle, and press R1 again. That adds the chassis heading
 *       to the same spot.</li>
 * </ol>
 *
 * <p>A place more than {@value #NEAR_POINT_INCHES} inches from every listed spot is saved as
 * an EXTRA spot: I, then J (TOP_I and TOP_J in the top half). Use them for the places you
 * shoot from most, and between two spots whose RPMs are far apart.
 *
 * <p>Saved lines stay on the screen until Stop. They are also written to the robot log
 * (tag SHOOTERPOINT) and added to the file {@code FIRST/shooter_points.txt} on the robot.
 *
 * <p>Start it with the robot exactly on the start pose, like Main TeleOp: every number
 * here depends on the pose being right.
 */
@TeleOp(name = ShooterPointTuner.NAME, group = RobotConstants.OpModeGroups.TEST)
public class ShooterPointTuner extends MainTeleOp {

    static final String NAME = "Test: Shooter Point Tuner";

    private static final double SMALL_STEP_RPM = 5.0;
    private static final double BIG_STEP_RPM = 25.0;
    /** Closer to a spot than this (inches) counts as being on it. */
    private static final double ON_POINT_INCHES = 3.0;
    /** Farther than this (inches) from every listed spot, a save goes to an extra spot. */
    static final double NEAR_POINT_INCHES = 6.0;
    /**
     * The extra spots of each half as {name, X, Y, RPM} from {@link ShooterSettings}. An RPM
     * above 0 means the spot is already in use there.
     */
    private static final Object[][] EXTRA_SPOTS = {
            {"I", ShooterSettings.I_X, ShooterSettings.I_Y, ShooterSettings.I_RPM},
            {"J", ShooterSettings.J_X, ShooterSettings.J_Y, ShooterSettings.J_RPM},
            {"TOP_I", ShooterSettings.TOP_I_X, ShooterSettings.TOP_I_Y, ShooterSettings.TOP_I_RPM},
            {"TOP_J", ShooterSettings.TOP_J_X, ShooterSettings.TOP_J_Y, ShooterSettings.TOP_J_RPM},
    };
    /**
     * With the turret within this many degrees of straight ahead and not tracking, a save
     * records the CHASSIS heading instead of the TURRET direction.
     */
    private static final double TURRET_STRAIGHT_DEGREES = 2.0;
    private static final String FILE_NAME = "shooter_points.txt";

    /** A spot to measure: its name in {@link ShooterSettings} and where it is. */
    static final class TuningPoint {
        final String name;
        final double x;
        final double y;
        final double headingDegrees;
        final String where;

        TuningPoint(String name, double x, double y, double headingDegrees, String where) {
            this.name = name;
            this.x = x;
            this.y = y;
            this.headingDegrees = headingDegrees;
            this.where = where;
        }
    }

    /**
     * The spots to measure, in Pedro field inches. Bottom half first, then the same spots
     * mirrored to the top half (same X, Y = 144 - Y, heading 270).
     *
     * <p>They are spread over the distance to the hive, from about 24 to 86 inches, because
     * the RPM goes by distance. B and D are the same distance on the left and on the right:
     * they should need the same RPM, which checks the pose and the aim.
     */
    static final TuningPoint[] POINTS = {
            new TuningPoint("A", 57, 13, 90, "middle, at the back wall"),
            new TuningPoint("B", 34, 14, 90, "left, at the back wall"),
            new TuningPoint("C", 15, 12, 90, "far left corner"),
            new TuningPoint("D", 84, 14, 90, "right, at the back wall"),
            new TuningPoint("E", 132, 12, 90, "far right corner"),
            new TuningPoint("F", 116, 13, 90, "between D and E"),
            new TuningPoint("G", 57, 24, 90, "middle, closer to the hive"),
            new TuningPoint("H", 57, 33, 90, "middle, closest to the hive"),
            new TuningPoint("TOP_A", 57, 131, 270, "middle, at the top wall"),
            new TuningPoint("TOP_B", 34, 130, 270, "left, at the top wall"),
            new TuningPoint("TOP_C", 15, 132, 270, "far left corner"),
            new TuningPoint("TOP_D", 84, 130, 270, "right, at the top wall"),
            new TuningPoint("TOP_E", 132, 132, 270, "far right corner"),
            new TuningPoint("TOP_F", 116, 131, 270, "between TOP_D and TOP_E"),
            new TuningPoint("TOP_G", 57, 120, 270, "middle, closer to the hive"),
            new TuningPoint("TOP_H", 57, 111, 270, "middle, closest to the hive"),
    };

    /** What has been measured at one spot so far. */
    static final class Row {
        double x;
        double y;
        double headingDegrees;
        double rpm;
        /** Lowest and highest RPM that scored last time, or NaN when saved without them. */
        double lowRpm = Double.NaN;
        double highRpm = Double.NaN;
        /** How many lowest-to-highest measurements the RPM is the average of. */
        int measurements;
        /** Sum of the middles of those measurements. */
        double middleSum;
        double turretDegrees = Double.NaN;
        double chassisDegrees = Double.NaN;
    }

    private final Gamepad tunerDriver = new Gamepad();
    private final ToggleButton rpmUp = new ToggleButton();
    private final ToggleButton rpmDown = new ToggleButton();
    private final ToggleButton rpmUpBig = new ToggleButton();
    private final ToggleButton rpmDownBig = new ToggleButton();
    private final ToggleButton rpmFromTable = new ToggleButton();
    private final ToggleButton markLow = new ToggleButton();
    private final ToggleButton markHigh = new ToggleButton();
    private final ToggleButton saveButton = new ToggleButton();
    private final ToggleButton forgetButton = new ToggleButton();

    /** Saved spots by name, in the order they were first saved. */
    private final Map<String, Row> rows = new LinkedHashMap<>();
    private double lowRpm = Double.NaN;
    private double highRpm = Double.NaN;
    private String lastSaveNote = "";

    private boolean started;
    private boolean tableEnabledBefore;
    private boolean tuningModeBefore;
    private double tuningRpmBefore;
    private double tuningKpBefore;

    @Override
    protected String displayName() {
        return NAME;
    }

    /**
     * Gamepad 1 with its tuning buttons taken out, so Main TeleOp does not also change the
     * drive speed or drive to a spot when they are pressed. Gamepad 2 is unchanged.
     */
    @Override
    protected void readGamepads() {
        tunerDriver.left_stick_x = gamepad1.left_stick_x;     // drive
        tunerDriver.left_stick_y = gamepad1.left_stick_y;
        tunerDriver.right_stick_x = gamepad1.right_stick_x;   // turn
        tunerDriver.share = gamepad1.share;                   // reset pose
        tunerDriver.left_bumper = gamepad1.left_bumper;       // slow mode
        tunerDriver.triangle = gamepad1.triangle;             // align chassis to the hive
        tunerDriver.cross = gamepad1.cross;                   // flower servo A/B
        driverPad = tunerDriver;
        operatorPad = gamepad2;
    }

    @Override
    protected void addControlsHelp(boolean flowerServo, boolean turretPresent) {
        telemetry.addLine("TUNER G1: Dpad Up/Down = RPM +5/-5  |  Dpad Right/Left = RPM +25/-25"
                + "  |  R3 = RPM from the table");
        telemetry.addLine("TUNER G1: Square = LOWEST RPM that scores  |  Circle = HIGHEST"
                + "  |  R1 = SAVE the spot  |  L3 + R3 = FORGET the nearest spot");
        telemetry.addLine("TUNER: no drive-to-spot and no drive speed buttons here;"
                + " everything else is Main TeleOp:");
        super.addControlsHelp(flowerServo, turretPresent);
    }

    /** Switches the flywheels to the tuning RPM, starting from what the table gives here. */
    @Override
    public void start() {
        super.start();
        tableEnabledBefore = ShooterRPMTable.ENABLED;
        tuningModeBefore = ShooterRPMTable.TUNING_MODE;
        tuningRpmBefore = ShooterRPMTable.TUNING_RPM;
        tuningKpBefore = ShooterRPMTable.TUNING_KP;
        started = true;

        ShooterRPMTable.TUNING_RPM = roundToStep(ShooterRPMTable.tunedRpmAt(robotPose()));
        ShooterRPMTable.TUNING_KP = ShooterSettings.P;
        ShooterRPMTable.ENABLED = true;
        ShooterRPMTable.TUNING_MODE = true;
    }

    @Override
    public void loop() {
        updateTunerButtons();
        super.loop();
    }

    /** Puts the table back the way it was, so the next OpMode does not stay in tuning mode. */
    @Override
    public void stop() {
        if (started) {
            started = false;
            ShooterRPMTable.ENABLED = tableEnabledBefore;
            ShooterRPMTable.TUNING_MODE = tuningModeBefore;
            ShooterRPMTable.TUNING_RPM = tuningRpmBefore;
            ShooterRPMTable.TUNING_KP = tuningKpBefore;
        }
        super.stop();
    }

    private void updateTunerButtons() {
        if (rpmUp.update(gamepad1.dpad_up)) {
            changeRpm(SMALL_STEP_RPM);
        }
        if (rpmDown.update(gamepad1.dpad_down)) {
            changeRpm(-SMALL_STEP_RPM);
        }
        if (rpmUpBig.update(gamepad1.dpad_right)) {
            changeRpm(BIG_STEP_RPM);
        }
        if (rpmDownBig.update(gamepad1.dpad_left)) {
            changeRpm(-BIG_STEP_RPM);
        }
        // Both sticks pressed in: forget the nearest spot. A stick is easy to press by
        // accident while driving, so one alone never forgets anything.
        boolean bothSticks = gamepad1.left_stick_button && gamepad1.right_stick_button;
        if (forgetButton.update(bothSticks)) {
            forget(robotPose());
        }
        if (rpmFromTable.update(gamepad1.right_stick_button && !gamepad1.left_stick_button)) {
            ShooterRPMTable.TUNING_RPM = roundToStep(ShooterRPMTable.tunedRpmAt(robotPose()));
        }
        // Options + Circle is how the Driver Station makes a controller gamepad 2: that press
        // must not mark anything.
        if (markLow.update(gamepad1.square && !gamepad1.options)) {
            lowRpm = ShooterRPMTable.TUNING_RPM;
        }
        if (markHigh.update(gamepad1.circle && !gamepad1.options)) {
            highRpm = ShooterRPMTable.TUNING_RPM;
        }
        if (saveButton.update(gamepad1.right_bumper)) {
            TurretSubsystem turret = turretOrNull();
            String line = save(robotPose(), turretIsStraight(turret),
                    turret != null ? turret.getActualGlobalDegrees() : Double.NaN);
            if (line != null) {
                gamepad1.rumble(1.0, 1.0, 200);
                RobotLog.ii("SHOOTERPOINT", "%s", line);
                appendToFile(line);
            }
        }
    }

    private static void changeRpm(double step) {
        ShooterRPMTable.TUNING_RPM = Math.max(ShooterRPMTable.MIN_RPM,
                Math.min(ShooterRPMTable.MAX_RPM, ShooterRPMTable.TUNING_RPM + step));
    }

    private static double roundToStep(double rpm) {
        return Math.round(rpm / SMALL_STEP_RPM) * SMALL_STEP_RPM;
    }

    /** @return true when a save should record the chassis heading: the turret points straight ahead */
    private static boolean turretIsStraight(TurretSubsystem turret) {
        return turret == null
                || (turret.getMode() != TurretSubsystem.TurretMode.TRACKING
                && Math.abs(turret.getCurrentAngleDegrees()) <= TURRET_STRAIGHT_DEGREES);
    }

    /** @return true when both RPM marks are set and the right way round */
    private boolean windowMarked() {
        return !Double.isNaN(lowRpm) && !Double.isNaN(highRpm) && highRpm >= lowRpm;
    }

    /**
     * Saves what is measured now into the row of the nearest spot, and clears the RPM marks.
     *
     * <ul>
     *   <li>RPM: the middle of the two marks when both are set, averaged with the middles
     *       saved for this spot before. A spot saved for the first time without them gets
     *       the RPM the flywheels are set to now.</li>
     *   <li>Turret not straight: the place of the robot and the TURRET direction.</li>
     *   <li>Turret straight ahead: the CHASSIS heading (and the place, for a new spot).</li>
     * </ul>
     *
     * @param pose                where the robot is
     * @param turretStraight      true when the turret points straight ahead and is not tracking
     * @param turretFieldDegrees  where the turret points on the field, 0 to 360
     * @return the spot's line for {@code ShooterSettings.java}, or null when nothing was
     *         saved because both extra spots of this half are taken
     */
    String save(Pose pose, boolean turretStraight, double turretFieldDegrees) {
        String name = rowNameAt(pose);
        if (name == null) {
            lastSaveNote = "NOT SAVED: this is not near a listed spot and both extra spots of"
                    + " this half are used";
            return null;
        }
        Row row = rows.get(name);
        boolean isNew = row == null;
        if (isNew) {
            row = new Row();
            rows.put(name, row);
        }
        double heading = to360(Math.toDegrees(pose.heading()));
        if (isNew || !turretStraight) {
            row.x = pose.x();
            row.y = pose.y();
            row.headingDegrees = heading;
        }
        String rpmNote;
        if (windowMarked()) {
            row.lowRpm = lowRpm;
            row.highRpm = highRpm;
            row.measurements++;
            row.middleSum += (lowRpm + highRpm) / 2.0;
            row.rpm = row.middleSum / row.measurements;
            rpmNote = row.measurements == 1
                    ? String.format(Locale.US, "RPM %.0f (middle of %.0f to %.0f)",
                    row.rpm, lowRpm, highRpm)
                    : String.format(Locale.US, "RPM %.0f (average of %d measurements, this one %.0f to %.0f)",
                    row.rpm, row.measurements, lowRpm, highRpm);
        } else if (isNew) {
            row.rpm = ShooterRPMTable.TUNING_RPM;
            rpmNote = String.format(Locale.US,
                    "RPM %.0f (the RPM now: no lowest and highest marked)", row.rpm);
        } else {
            rpmNote = String.format(Locale.US, "RPM kept at %.0f", row.rpm);
        }
        String aimNote;
        if (turretStraight) {
            row.chassisDegrees = heading;
            aimNote = String.format(Locale.US, "CHASSIS %.1f", heading);
        } else {
            row.turretDegrees = turretFieldDegrees;
            aimNote = String.format(Locale.US, "TURRET %.1f", turretFieldDegrees);
        }
        lowRpm = Double.NaN;
        highRpm = Double.NaN;
        lastSaveNote = String.format(Locale.US, "saved %s: %s, %s", name, rpmNote, aimNote);
        return settingsLine(name, row);
    }

    /**
     * The spot a save at a pose goes to: the listed spot within {@value #NEAR_POINT_INCHES}
     * inches, otherwise an extra spot of that half. The extra spot is the one already at this
     * place (saved now, or in {@link ShooterSettings}), or else the first one not in use.
     *
     * @return the spot's name in {@link ShooterSettings}, or null when the place is not near
     *         a listed spot and both extra spots of that half are in use somewhere else
     */
    String rowNameAt(Pose pose) {
        TuningPoint point = nearestPoint(pose);
        if (Math.hypot(pose.x() - point.x, pose.y() - point.y) <= NEAR_POINT_INCHES) {
            return point.name;
        }
        boolean top = pose.y() >= RobotConstants.Turret.SIDE_SWITCH_Y_INCHES;
        String free = null;
        for (Object[] extra : EXTRA_SPOTS) {
            String name = (String) extra[0];
            if (name.startsWith("TOP_") != top) {
                continue;
            }
            // Where this extra spot is: as saved now, or else as it is in ShooterSettings.
            Row saved = rows.get(name);
            boolean inUse = saved != null || (Double) extra[3] > 0.0;
            double x = saved != null ? saved.x : (Double) extra[1];
            double y = saved != null ? saved.y : (Double) extra[2];
            if (inUse && Math.hypot(pose.x() - x, pose.y() - y) <= NEAR_POINT_INCHES) {
                return name;
            }
            if (!inUse && free == null) {
                free = name;
            }
        }
        return free;
    }

    /** Throws away what is saved for the spot nearest to a pose, and the RPM marks. */
    void forget(Pose pose) {
        String name = rowNameAt(pose);
        lowRpm = Double.NaN;
        highRpm = Double.NaN;
        lastSaveNote = name != null && rows.remove(name) != null
                ? "forgot " + name + ": measure it again"
                : "nothing saved at this place yet";
    }

    /** @return a spot's line, ready to replace the one in {@code ShooterSettings.java} */
    static String settingsLine(String name, Row row) {
        return String.format(Locale.US,
                "public static final double %1$s_X = %2$.1f, %1$s_Y = %3$.1f, %1$s_HEADING = %4$.1f,"
                        + " %1$s_RPM = %5$.0f, %1$s_P = P, %1$s_TURRET = %6$s, %1$s_CHASSIS = %7$s;",
                name, row.x, row.y, row.headingDegrees, row.rpm,
                degreesText(row.turretDegrees), degreesText(row.chassisDegrees));
    }

    private static String degreesText(double degrees) {
        return Double.isNaN(degrees) ? "NOT_MEASURED" : String.format(Locale.US, "%.1f", degrees);
    }

    /** @return the spot of {@link #POINTS} nearest to a pose, on the pose's half of the field */
    static TuningPoint nearestPoint(Pose pose) {
        boolean top = pose.y() >= RobotConstants.Turret.SIDE_SWITCH_Y_INCHES;
        TuningPoint nearest = null;
        double nearestInches = Double.POSITIVE_INFINITY;
        for (TuningPoint point : POINTS) {
            if ((point.y >= RobotConstants.Turret.SIDE_SWITCH_Y_INCHES) != top) {
                continue;
            }
            double inches = Math.hypot(pose.x() - point.x, pose.y() - point.y);
            if (inches < nearestInches) {
                nearestInches = inches;
                nearest = point;
            }
        }
        return nearest;
    }

    private static double to360(double degrees) {
        double wrapped = degrees % 360.0;
        return wrapped < 0.0 ? wrapped + 360.0 : wrapped;
    }

    /** Adds a saved line to the file on the robot. A failure only shows a note: tuning goes on. */
    private void appendToFile(String line) {
        try {
            File file = new File(AppUtil.FIRST_FOLDER, FILE_NAME);
            try (FileWriter writer = new FileWriter(file, true)) {
                writer.write(new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date())
                        + "  " + line + System.lineSeparator());
            }
        } catch (Exception | LinkageError problem) {
            lastSaveNote += " (not written to " + FILE_NAME + ": " + problem + ")";
        }
    }

    @Override
    protected void addTopTelemetry() {
        Pose pose = robotPose();
        TuningPoint point = nearestPoint(pose);
        double inches = Math.hypot(pose.x() - point.x, pose.y() - point.y);
        telemetry.addLine("=== SHOOTER POINT TUNER ===");
        telemetry.addData("Spot", "%s (%s): X %.0f, Y %.0f, heading %.0f. Robot is %.1f in away%s",
                point.name, point.where, point.x, point.y, point.headingDegrees, inches,
                inches <= ON_POINT_INCHES ? " = ON IT" : "");
        if (inches > NEAR_POINT_INCHES) {
            String extra = rowNameAt(pose);
            telemetry.addData("Not near a listed spot", extra != null
                    ? "R1 saves this place as EXTRA spot " + extra
                    : "R1 saves NOTHING: both extra spots of this half are used");
        }
        telemetry.addData("Robot", "X %.1f, Y %.1f, heading %.1f | hive distance %.1f in",
                pose.x(), pose.y(), to360(Math.toDegrees(pose.heading())),
                ShooterRPMTable.distanceToHive(pose.x(), pose.y(), pose.heading()));
        telemetry.addData("RPM", "%.0f (G1 Dpad Up/Down 5, Right/Left 25, R3 = table: %.0f)",
                ShooterRPMTable.TUNING_RPM, ShooterRPMTable.tunedRpmAt(pose));

        OuttakeSubsystem flywheels = flywheels();
        String volley = Double.isNaN(flywheels.getVolleyLowestRpm()) ? ""
                : String.format(Locale.US, " | last volley fell to %.0f",
                flywheels.getVolleyLowestRpm());
        telemetry.addData("Wheels", "steady %.0f / %.0f RPM%s",
                flywheels.getAverageLeftRpm(), flywheels.getAverageRightRpm(), volley);

        String middle = windowMarked()
                ? String.format(Locale.US, " -> middle %.0f", (lowRpm + highRpm) / 2.0)
                : !Double.isNaN(lowRpm) && !Double.isNaN(highRpm) ? " -> LOWEST IS ABOVE HIGHEST, mark again"
                : "";
        telemetry.addData("Scores from", "%s (Square) to %s (Circle)%s",
                rpmText(lowRpm), rpmText(highRpm), middle);

        TurretSubsystem turret = turretOrNull();
        if (turretIsStraight(turret)) {
            telemetry.addData("R1 saves", "CHASSIS heading %.1f (turret is straight ahead)",
                    to360(Math.toDegrees(pose.heading())));
        } else {
            telemetry.addData("R1 saves", "TURRET direction %.1f (G2 Dpad Up first for the chassis heading)",
                    turret.getActualGlobalDegrees());
        }
        if (!lastSaveNote.isEmpty()) {
            telemetry.addLine(lastSaveNote);
        }
        for (Map.Entry<String, Row> entry : rows.entrySet()) {
            telemetry.addLine(settingsLine(entry.getKey(), entry.getValue()));
        }
        telemetry.addLine("===========================");
    }

    private static String rpmText(double rpm) {
        return Double.isNaN(rpm) ? "not marked" : String.format(Locale.US, "%.0f", rpm);
    }
}
