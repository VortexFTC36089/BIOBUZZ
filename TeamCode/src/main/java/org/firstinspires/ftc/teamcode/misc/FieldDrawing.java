package org.firstinspires.ftc.teamcode.misc;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;
import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.pedropathing.math.Pose;

import java.util.ArrayDeque;
import java.util.Iterator;
import org.firstinspires.ftc.teamcode.outtake.ShooterSettings;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.homing.ChassisAlignTable;
import org.firstinspires.ftc.teamcode.homing.TurretAngleTable;
import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * Draws the robot and the aiming on the Panels Field widget, in Pedro field inches.
 *
 * <p>Call {@link #draw} once per loop. It draws, when the matching switch is on:
 * <ul>
 *    <li>the robot (circle and a heading line) and a trail of where it has been,</li>
 *    <li>the two hive targets (the side being aimed at is filled) and the Y line where the
 *        aimed side switches,</li>
 *    <li>the turret: the line to the hive that geometry gives, and the line the turret really
 *        points along,</li>
 *    <li>the chassis align heading: where Triangle turns the robot to, held pose included,</li>
 *    <li>the measured shot spots of {@link ShooterSettings} (A to H and TOP A to E),</li>
 *    <li>the tuned points of {@link TurretAngleTable} and {@link ChassisAlignTable}.</li>
 * </ul>
 *
 * <p>Every switch is live in Panels under {@code FieldDrawing}. Drawing never stops the
 * OpMode: if it throws, it switches itself off and says so in the log.
 */
@Configurable
public final class FieldDrawing {

    @Sorter(sort = 0) public static boolean ENABLED = true;
    @Sorter(sort = 1) public static boolean SHOW_ROBOT = true;
    @Sorter(sort = 2) public static boolean SHOW_TRAIL = true;
    @Sorter(sort = 3) public static boolean SHOW_HIVES = true;
    @Sorter(sort = 4) public static boolean SHOW_TURRET_LINES = true;
    @Sorter(sort = 5) public static boolean SHOW_ALIGN_HEADING = true;
    @Sorter(sort = 6) public static boolean SHOW_SHOT_SPOTS = true;
    @Sorter(sort = 7) public static boolean SHOW_TUNED_POINTS = true;

    /** Drawn robot size: radius of the circle, inches. */
    @Sorter(sort = 10) public static double ROBOT_RADIUS_IN = 9.0;
    /** A new trail point is added once the robot has moved this far, inches. */
    @Sorter(sort = 11) public static double TRAIL_STEP_IN = 1.5;
    /** The trail keeps this many points, then forgets the oldest. */
    @Sorter(sort = 12) public static int TRAIL_MAX_POINTS = 150;
    /** Length of the aim and heading lines, inches. */
    @Sorter(sort = 13) public static double LINE_LENGTH_IN = 60.0;

    // Colors (CSS hex). Edit here to restyle.
    private static final String ROBOT = "#3F51B5";
    private static final String TRAIL = "#9E9E9E";
    private static final String HIVE = "#FFC107";
    private static final String SIDE_LINE = "#BDBDBD";
    private static final String TURRET_CALCULATED = "#4CAF50";
    private static final String TURRET_ACTUAL = "#FF9800";
    private static final String ALIGN = "#E91E63";
    private static final String SHOT_SPOT = "#9C27B0";
    private static final String TUNED_TURRET = "#00BCD4";
    private static final String TUNED_CHASSIS = "#795548";
    private static final String CLEAR = "transparent";

    /** {x, y} of the measured spots that have a position (G and H are 0, 0 until used). */
    private static final double[][] SHOT_SPOTS = {
            {ShooterSettings.A_X, ShooterSettings.A_Y},
            {ShooterSettings.B_X, ShooterSettings.B_Y},
            {ShooterSettings.C_X, ShooterSettings.C_Y},
            {ShooterSettings.D_X, ShooterSettings.D_Y},
            {ShooterSettings.E_X, ShooterSettings.E_Y},
            {ShooterSettings.F_X, ShooterSettings.F_Y},
            {ShooterSettings.G_X, ShooterSettings.G_Y},
            {ShooterSettings.H_X, ShooterSettings.H_Y},
            {ShooterSettings.TOP_A_X, ShooterSettings.TOP_A_Y},
            {ShooterSettings.TOP_B_X, ShooterSettings.TOP_B_Y},
            {ShooterSettings.TOP_C_X, ShooterSettings.TOP_C_Y},
            {ShooterSettings.TOP_D_X, ShooterSettings.TOP_D_Y},
            {ShooterSettings.TOP_E_X, ShooterSettings.TOP_E_Y},
    };

    private static final ArrayDeque<double[]> trail = new ArrayDeque<>();
    private static boolean failed = false;

    private FieldDrawing() {
        // Utility class.
    }

    /** Forgets the trail, for example at the start of an OpMode. */
    public static void reset() {
        trail.clear();
        failed = false;
    }

    /**
     * For the autonomous OpModes: draws one frame with no align heading. The aimed side comes
     * from the turret, or from the robot's side of the field when there is no turret.
     */
    public static void draw(Pose pose, TurretSubsystem turret) {
        if (pose == null) {
            return;
        }
        boolean top = turret != null
                ? turret.isAimingAtTopSide()
                : pose.y() >= RobotConstants.Turret.SIDE_SWITCH_Y_INCHES;
        draw(pose, top, Double.NaN, turret);
    }

    /**
     * Draws one frame. Cheap when Panels is not asking for a new frame yet.
     *
     * @param pose              where the robot is now (Pedro field inches, radians)
     * @param topSide           true while aiming at the top hive side
     * @param heldHeadingRad    the heading a follower hold is holding, or NaN when none. When
     *                          NaN the heading the chassis align would turn to is worked out
     *                          from the pose.
     * @param turret            the turret, or null when there is none
     */
    public static void draw(Pose pose, boolean topSide, double heldHeadingRad,
                            TurretSubsystem turret) {
        if (!ENABLED || failed || pose == null) {
            return;
        }
        try {
            addTrailPoint(pose);

            FieldManager field = PanelsField.INSTANCE.getField();
            if (!field.getShouldUpdateCanvas()) {
                return;
            }
            field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());

            if (SHOW_HIVES) {
                drawHives(field, topSide);
            }
            if (SHOW_SHOT_SPOTS) {
                drawShotSpots(field);
            }
            if (SHOW_TUNED_POINTS) {
                drawTunedPoints(field);
            }
            if (SHOW_TRAIL) {
                drawTrail(field);
            }
            if (SHOW_ALIGN_HEADING) {
                double heading = Double.isNaN(heldHeadingRad)
                        ? ChassisAlignTable.aimHeading(pose, topSide) : heldHeadingRad;
                drawRay(field, pose.x(), pose.y(), heading, ALIGN, 0.4);
            }
            if (SHOW_TURRET_LINES && turret != null) {
                drawTurretLines(field, pose, turret);
            }
            if (SHOW_ROBOT) {
                drawRobot(field, pose);
            }
            field.update();
        } catch (RuntimeException e) {
            failed = true;
            com.qualcomm.robotcore.util.RobotLog.ee("FieldDrawing",
                    e, "Field drawing switched off after an error");
        }
    }

    // ---------------------------------------------------------------- Trail

    private static void addTrailPoint(Pose pose) {
        if (!SHOW_TRAIL) {
            return;
        }
        double[] last = trail.peekLast();
        if (last == null || Math.hypot(pose.x() - last[0], pose.y() - last[1]) >= TRAIL_STEP_IN) {
            trail.addLast(new double[] {pose.x(), pose.y()});
        }
        while (trail.size() > Math.max(2, TRAIL_MAX_POINTS)) {
            trail.removeFirst();
        }
    }

    private static void drawTrail(FieldManager field) {
        field.setStyle(CLEAR, TRAIL, 0.3);
        double[] previous = null;
        for (Iterator<double[]> it = trail.iterator(); it.hasNext(); ) {
            double[] point = it.next();
            if (previous != null) {
                field.moveCursor(previous[0], previous[1]);
                field.line(point[0], point[1]);
            }
            previous = point;
        }
    }

    // ---------------------------------------------------------------- Pieces

    private static void drawRobot(FieldManager field, Pose pose) {
        field.setStyle(CLEAR, ROBOT, 0.6);
        field.moveCursor(pose.x(), pose.y());
        field.circle(ROBOT_RADIUS_IN);
        // Heading line: the way the robot's front points.
        field.moveCursor(pose.x(), pose.y());
        field.line(pose.x() + ROBOT_RADIUS_IN * Math.cos(pose.heading()),
                pose.y() + ROBOT_RADIUS_IN * Math.sin(pose.heading()));
    }

    private static void drawHives(FieldManager field, boolean topSide) {
        double switchY = RobotConstants.Turret.SIDE_SWITCH_Y_INCHES;
        field.setStyle(CLEAR, SIDE_LINE, 0.2);
        field.moveCursor(0.0, switchY);
        field.line(144.0, switchY);

        drawHive(field, RobotConstants.Turret.TOP_TARGET_X_INCHES,
                RobotConstants.Turret.TOP_TARGET_Y_INCHES, topSide);
        drawHive(field, RobotConstants.Turret.BOTTOM_TARGET_X_INCHES,
                RobotConstants.Turret.BOTTOM_TARGET_Y_INCHES, !topSide);
    }

    /** A hive target: filled while it is the side being aimed at. */
    private static void drawHive(FieldManager field, double x, double y, boolean aimedAt) {
        field.setStyle(aimedAt ? HIVE : CLEAR, HIVE, 0.4);
        field.moveCursor(x, y);
        field.circle(3.0);
    }

    private static void drawShotSpots(FieldManager field) {
        field.setStyle(CLEAR, SHOT_SPOT, 0.3);
        for (double[] spot : SHOT_SPOTS) {
            if (spot[0] == 0.0 && spot[1] == 0.0) {
                continue; // unused spare spot
            }
            field.moveCursor(spot[0], spot[1]);
            field.circle(2.0);
        }
    }

    private static void drawTunedPoints(FieldManager field) {
        field.setStyle(CLEAR, TUNED_TURRET, 0.3);
        tuned(field, TurretAngleTable.BOTTOM1_TUNED, TurretAngleTable.BOTTOM1_X, TurretAngleTable.BOTTOM1_Y);
        tuned(field, TurretAngleTable.BOTTOM2_TUNED, TurretAngleTable.BOTTOM2_X, TurretAngleTable.BOTTOM2_Y);
        tuned(field, TurretAngleTable.BOTTOM3_TUNED, TurretAngleTable.BOTTOM3_X, TurretAngleTable.BOTTOM3_Y);
        tuned(field, TurretAngleTable.TOP1_TUNED, TurretAngleTable.TOP1_X, TurretAngleTable.TOP1_Y);
        tuned(field, TurretAngleTable.TOP2_TUNED, TurretAngleTable.TOP2_X, TurretAngleTable.TOP2_Y);
        tuned(field, TurretAngleTable.TOP3_TUNED, TurretAngleTable.TOP3_X, TurretAngleTable.TOP3_Y);

        field.setStyle(CLEAR, TUNED_CHASSIS, 0.3);
        tuned(field, ChassisAlignTable.BOTTOM1_TUNED, ChassisAlignTable.BOTTOM1_X, ChassisAlignTable.BOTTOM1_Y);
        tuned(field, ChassisAlignTable.BOTTOM2_TUNED, ChassisAlignTable.BOTTOM2_X, ChassisAlignTable.BOTTOM2_Y);
        tuned(field, ChassisAlignTable.BOTTOM3_TUNED, ChassisAlignTable.BOTTOM3_X, ChassisAlignTable.BOTTOM3_Y);
        tuned(field, ChassisAlignTable.TOP1_TUNED, ChassisAlignTable.TOP1_X, ChassisAlignTable.TOP1_Y);
        tuned(field, ChassisAlignTable.TOP2_TUNED, ChassisAlignTable.TOP2_X, ChassisAlignTable.TOP2_Y);
        tuned(field, ChassisAlignTable.TOP3_TUNED, ChassisAlignTable.TOP3_X, ChassisAlignTable.TOP3_Y);
    }

    /** A small square, in the style already set, when the table point is tuned. */
    private static void tuned(FieldManager field, boolean isTuned, double x, double y) {
        if (!isTuned) {
            return;
        }
        field.moveCursor(x - 1.5, y - 1.5);
        field.rect(3.0, 3.0);
    }

    private static void drawTurretLines(FieldManager field, Pose pose, TurretSubsystem turret) {
        double cosH = Math.cos(pose.heading());
        double sinH = Math.sin(pose.heading());
        double pivotX = pose.x() + (RobotConstants.Turret.OFFSET_X_INCHES * cosH
                - RobotConstants.Turret.OFFSET_Y_INCHES * sinH);
        double pivotY = pose.y() + (RobotConstants.Turret.OFFSET_X_INCHES * sinH
                + RobotConstants.Turret.OFFSET_Y_INCHES * cosH);

        // Where geometry says the hive is, from the turret pivot.
        field.setStyle(CLEAR, TURRET_CALCULATED, 0.3);
        field.moveCursor(pivotX, pivotY);
        field.line(turret.getTargetX(), turret.getTargetY());

        // Where the turret really points: its angle on the robot plus the robot heading.
        drawRay(field, pivotX, pivotY,
                turret.getCurrentAngleRadians() + pose.heading(), TURRET_ACTUAL, 0.5);
    }

    private static void drawRay(FieldManager field, double x, double y, double headingRad,
                                String color, double width) {
        field.setStyle(CLEAR, color, width);
        field.moveCursor(x, y);
        field.line(x + LINE_LENGTH_IN * Math.cos(headingRad),
                y + LINE_LENGTH_IN * Math.sin(headingRad));
    }
}
