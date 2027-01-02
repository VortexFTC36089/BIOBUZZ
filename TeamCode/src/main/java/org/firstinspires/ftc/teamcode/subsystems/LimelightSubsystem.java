package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Limelight 3A on the chassis, on a servo that tips it forward or backward, reading the
 * AprilTags under the hive cells. Everything is set in {@link RobotConstants.Limelight}.
 *
 * <h3>What it is used for</h3>
 * <ul>
 *   <li>Relocalize: {@link #relocalizedPose(Pose)} gives the robot's X and Y from the tags
 *       (heading from the Pinpoint). Main TeleOp puts it into the follower on Gamepad 1
 *       Share.</li>
 *   <li>Turret trim: {@link #turretTrimDegrees} is a small, limited correction to the turret's
 *       odometry aim. It fades to zero when the tags are lost.</li>
 *   <li>RPM: {@link #shooterPose(Pose)} is the pose to read the RPM table with: the camera's
 *       while the tags are in view, the odometry one otherwise.</li>
 *   <li>Start of auto: {@link #addStartCheck} shows OK / WARNING / NO TAG on the init screen.
 *       It only reports: it never changes the pose and never holds up Play.</li>
 * </ul>
 *
 * <h3>How the camera corrects odometry</h3>
 * Each camera frame gives a position ({@link HiveTagSolver}). It is compared with where
 * odometry said the robot was at the moment the picture was taken (the pose is remembered for
 * the last second, because a frame is some tens of milliseconds old when it arrives). The
 * difference, smoothed over a few frames, is "how far odometry is off". Adding it to the live
 * odometry pose gives the corrected pose, which stays right while the robot moves.
 *
 * <h3>The servo</h3>
 * The camera is on the chassis, so it only sees the hive when the chassis points at it (or
 * away from it), within about 27 degrees to either side. The servo has two positions: looking
 * forward and looking backward, both tilted up at the tags. The one that faces the hive is
 * picked from the robot's pose, the same way the turret picks its hive side. In the backward
 * position the picture is upside down; the math allows for that.
 *
 * <h3>Limelight settings (its web page)</h3>
 * Pipeline {@link RobotConstants.Limelight#PIPELINE}: type AprilTag, family 36h11, tag size
 * 82.55 mm (3.25 in), Full 3D on, the highest resolution that still gives a good frame rate
 * (the tags are small), a short exposure, and the crosshair left in the middle. The
 * Limelight's own "robot pose" and field map are NOT used: the tags move when a hive tips and
 * the camera flips over, which that pose cannot follow.
 *
 * <p>If the Limelight or its servo is not in the robot configuration nothing here throws: the
 * camera jobs are skipped and the Driver Station says what is missing.
 */
public class LimelightSubsystem {

    private static final double INCHES_PER_METER = 39.37007874;
    private static final int HISTORY_SIZE = 64;
    private static final double NOTE_SECONDS = 4.0;
    /** The Limelight's tag distances may be this far from what the tag spacing gives before it is flagged. */
    private static final double DISTANCE_CHECK_PERCENT = 5.0;

    private final Limelight3A limelight;
    private final Servo servo;

    // ---- Which way the camera looks ----
    private boolean facingBackward = false;
    private boolean facingChosen = false;
    private long facingChangedNanos = 0L;

    // ---- Odometry poses of the last second, to find where the robot was when a frame was taken ----
    private final long[] historyNanos = new long[HISTORY_SIZE];
    private final double[] historyX = new double[HISTORY_SIZE];
    private final double[] historyY = new double[HISTORY_SIZE];
    private final double[] historyHeading = new double[HISTORY_SIZE];
    private int historyCount = 0;
    private int historyNext = 0;

    // ---- Camera frames ----
    private double lastFrameKey = Double.NaN;
    /** The last frame that was worked on, for the Driver Station. Null before the first one. */
    private HiveTagSolver.Fix lastFix = null;
    private String frameNote = "no camera frame yet";
    private int goodFramesInRow = 0;
    private long lastGoodNanos = 0L;
    /** Camera position minus odometry position, smoothed, inches. */
    private double offsetX = 0.0;
    private double offsetY = 0.0;
    /** Pose from the tags alone (no Pinpoint heading), smoothed. For the start check. */
    private boolean tagPoseValid = false;
    private long tagPoseNanos = 0L;
    private double tagPoseX = 0.0;
    private double tagPoseY = 0.0;
    private double tagPoseHeadingRad = 0.0;

    // ---- Turret trim ----
    private double trimDegrees = 0.0;
    private long trimNanos = 0L;

    /** Time of the last {@link #update}. */
    private long nowNanos = 0L;
    private String relocalizeNote = "";
    private long relocalizeNoteNanos = 0L;

    /**
     * Looks up the camera and its servo and starts reading the camera. Never throws: a device
     * that is not in the robot configuration is simply not used.
     */
    public LimelightSubsystem(HardwareMap hardwareMap) {
        this(lookUp(hardwareMap, Limelight3A.class, RobotConstants.Limelight.NAME),
                lookUp(hardwareMap, Servo.class, RobotConstants.Limelight.SERVO));
    }

    /** For tests: the devices are handed in (either may be null). */
    LimelightSubsystem(Limelight3A limelight, Servo servo) {
        this.limelight = limelight;
        this.servo = servo;
        if (limelight != null) {
            limelight.setPollRateHz(RobotConstants.Limelight.POLL_RATE_HZ);
            limelight.pipelineSwitch(RobotConstants.Limelight.PIPELINE);
            limelight.start();
        }
    }

    private static <T> T lookUp(HardwareMap hardwareMap, Class<T> type, String name) {
        try {
            return hardwareMap.tryGet(type, name);
        } catch (RuntimeException problem) {
            return null;
        }
    }

    /** @return true when the camera is in the robot configuration and switched on in the settings */
    public boolean isPresent() {
        return limelight != null && RobotConstants.Limelight.ENABLED;
    }

    /** Stops reading the camera. Call when the OpMode ends, or when the camera is no longer needed. */
    public void stop() {
        if (limelight != null) {
            limelight.stop();
        }
    }

    /**
     * Call once per loop, after the follower was updated. Points the camera, and takes in the
     * camera's newest frame if there is a new one. Does not block.
     *
     * @param odometryPose the follower's pose right now
     * @param targetX      field X of the hive side the robot is shooting at, Pedro inches
     * @param targetY      field Y of it
     */
    public void update(Pose odometryPose, double targetX, double targetY) {
        long now = System.nanoTime();
        beginLoop(now, odometryPose, targetX, targetY);
        if (isPresent()) {
            readCamera(now);
        }
    }

    /** The part of {@link #update} that does not need the camera. */
    void beginLoop(long now, Pose odometryPose, double targetX, double targetY) {
        nowNanos = now;
        rememberPose(now, odometryPose);
        pointCamera(now, odometryPose, targetX, targetY);
        // Tags lost for too long: the old reading is dropped, odometry is on its own again.
        if (goodFramesInRow > 0 && secondsSince(lastGoodNanos) > RobotConstants.Limelight.HOLD_SECONDS) {
            goodFramesInRow = 0;
        }
        if (tagPoseValid && secondsSince(tagPoseNanos) > RobotConstants.Limelight.HOLD_SECONDS) {
            tagPoseValid = false;
        }
    }

    /** Picks the servo position that faces the hive and sends it. */
    private void pointCamera(long now, Pose pose, double targetX, double targetY) {
        boolean backward = false;
        if (RobotConstants.Limelight.SERVO_ENABLED) {
            // Where the hive is, seen from the robot: 0 = straight ahead, 180 = straight behind.
            double dx = targetX - pose.x();
            double dy = targetY - pose.y();
            double cosH = Math.cos(pose.heading());
            double sinH = Math.sin(pose.heading());
            double ahead = dx * cosH + dy * sinH;
            double left = -dx * sinH + dy * cosH;
            double offAhead = Math.abs(Math.toDegrees(Math.atan2(left, ahead)));
            double band = RobotConstants.Limelight.FACING_HYSTERESIS_DEG;
            backward = facingBackward;
            if (!facingChosen) {
                backward = offAhead > 90.0;
            } else if (offAhead > 90.0 + band) {
                backward = true;
            } else if (offAhead < 90.0 - band) {
                backward = false;
            }
        }
        if (!facingChosen || backward != facingBackward) {
            // The camera is on its way: frames do not count until it has arrived.
            facingChangedNanos = now;
        }
        facingBackward = backward;
        facingChosen = true;
        if (servo != null && RobotConstants.Limelight.SERVO_ENABLED) {
            // Sent every loop so a position edited in Panels moves the servo right away.
            servo.setPosition(backward
                    ? RobotConstants.Limelight.BACKWARD_SERVO_POSITION
                    : RobotConstants.Limelight.FORWARD_SERVO_POSITION);
        }
    }

    /** @return where the lens is on the robot in the position the camera is in now */
    private HiveTagSolver.Camera camera() {
        return facingBackward
                ? new HiveTagSolver.Camera(
                        RobotConstants.Limelight.BACKWARD_X_INCHES,
                        RobotConstants.Limelight.CAMERA_Y_INCHES,
                        RobotConstants.Limelight.BACKWARD_HEIGHT_INCHES,
                        RobotConstants.Limelight.BACKWARD_PITCH_DEG,
                        RobotConstants.Limelight.CAMERA_YAW_DEG,
                        RobotConstants.Limelight.CAMERA_ROLL_DEG)
                : new HiveTagSolver.Camera(
                        RobotConstants.Limelight.FORWARD_X_INCHES,
                        RobotConstants.Limelight.CAMERA_Y_INCHES,
                        RobotConstants.Limelight.FORWARD_HEIGHT_INCHES,
                        RobotConstants.Limelight.FORWARD_PITCH_DEG,
                        RobotConstants.Limelight.CAMERA_YAW_DEG,
                        RobotConstants.Limelight.CAMERA_ROLL_DEG);
    }

    /** Takes the camera's newest result, if it is a frame that was not seen before. */
    private void readCamera(long now) {
        LLResult result = limelight.getLatestResult();
        if (result == null) {
            return;
        }
        // The Control Hub asks the camera more often than the camera makes frames, so the
        // same frame comes back several times. Its time stamp tells them apart.
        double key = result.getTimestamp();
        if (key == 0.0) {
            key = result.getControlHubTimeStamp();
        }
        if (key == lastFrameKey) {
            return;
        }
        lastFrameKey = key;

        List<HiveTagSolver.Sighting> sightings = new ArrayList<>();
        if (result.isValid()) {
            for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                if (!HiveTagSolver.isHiveTag(tag.getFiducialId())) {
                    continue;
                }
                // Only the LENGTH of this vector is used (lens to tag), so it does not matter
                // which way the camera is turned or which way its axes are named.
                Position toTag = tag.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.METER);
                double rangeInches = INCHES_PER_METER
                        * Math.sqrt(toTag.x * toTag.x + toTag.y * toTag.y + toTag.z * toTag.z);
                sightings.add(new HiveTagSolver.Sighting(tag.getFiducialId(),
                        tag.getTargetXDegrees(), tag.getTargetYDegrees(), rangeInches));
            }
        }
        double ageMs = result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency();
        acceptFrame(now, ageMs, sightings);
    }

    /**
     * Works one camera frame into the reading.
     *
     * @param now       time of this loop, as {@link System#nanoTime()}
     * @param ageMs     how long ago the picture was taken, milliseconds
     * @param sightings the hive tags in the frame
     */
    void acceptFrame(long now, double ageMs, List<HiveTagSolver.Sighting> sightings) {
        // Only a servo that is really being driven needs time to arrive.
        if (servo != null && RobotConstants.Limelight.SERVO_ENABLED
                && (now - facingChangedNanos) / 1.0e9 < RobotConstants.Limelight.SERVO_SETTLE_SECONDS) {
            frameNote = "camera is turning";
            return;
        }
        if (!(ageMs >= 0.0) || ageMs > RobotConstants.Limelight.MAX_LATENCY_MS) {
            frameNote = String.format(Locale.US, "frame too old (%.0f ms)", ageMs);
            return;
        }
        double[] then = poseAt(now - (long) (ageMs * 1.0e6));
        if (then == null) {
            return;
        }
        HiveTagSolver.Fix fix = HiveTagSolver.solve(sightings, camera(), then[2]);
        lastFix = fix;
        if (!fix.valid) {
            frameNote = fix.problem;
            return;
        }
        frameNote = "";

        double weight = Math.max(0.01, Math.min(1.0, RobotConstants.Limelight.FRAME_WEIGHT));
        double newOffsetX = fix.x - then[0];
        double newOffsetY = fix.y - then[1];
        if (goodFramesInRow == 0) {
            offsetX = newOffsetX;
            offsetY = newOffsetY;
        } else {
            offsetX += weight * (newOffsetX - offsetX);
            offsetY += weight * (newOffsetY - offsetY);
        }
        goodFramesInRow++;
        lastGoodNanos = now;

        if (fix.hasTagHeading) {
            if (!tagPoseValid) {
                tagPoseX = fix.tagX;
                tagPoseY = fix.tagY;
                tagPoseHeadingRad = fix.tagHeadingRad;
            } else {
                tagPoseX += weight * (fix.tagX - tagPoseX);
                tagPoseY += weight * (fix.tagY - tagPoseY);
                tagPoseHeadingRad += weight
                        * AngleUnit.normalizeRadians(fix.tagHeadingRad - tagPoseHeadingRad);
            }
            tagPoseValid = true;
            tagPoseNanos = now;
        }
    }

    // ---- Pose history ----

    private void rememberPose(long now, Pose pose) {
        historyNanos[historyNext] = now;
        historyX[historyNext] = pose.x();
        historyY[historyNext] = pose.y();
        historyHeading[historyNext] = pose.heading();
        historyNext = (historyNext + 1) % HISTORY_SIZE;
        historyCount = Math.min(historyCount + 1, HISTORY_SIZE);
    }

    /**
     * @return {x, y, heading} odometry had at a past moment, between the two remembered poses
     *         around it; the oldest or newest one if the moment is outside what is
     *         remembered; null if nothing is remembered
     */
    private double[] poseAt(long nanos) {
        if (historyCount == 0) {
            return null;
        }
        int newest = (historyNext - 1 + HISTORY_SIZE) % HISTORY_SIZE;
        int later = newest;
        for (int step = 1; step < historyCount; step++) {
            int earlier = (newest - step + HISTORY_SIZE) % HISTORY_SIZE;
            if (historyNanos[earlier] <= nanos) {
                long span = historyNanos[later] - historyNanos[earlier];
                double t = span > 0L
                        ? Math.max(0.0, Math.min(1.0, (double) (nanos - historyNanos[earlier]) / span))
                        : 0.0;
                return new double[] {
                        historyX[earlier] + t * (historyX[later] - historyX[earlier]),
                        historyY[earlier] + t * (historyY[later] - historyY[earlier]),
                        historyHeading[earlier] + t * AngleUnit.normalizeRadians(
                                historyHeading[later] - historyHeading[earlier]),
                };
            }
            later = earlier;
        }
        // Older than everything remembered (later is the oldest), or only one pose so far.
        return new double[] {historyX[later], historyY[later], historyHeading[later]};
    }

    // ---- The reading ----

    private double secondsSince(long nanos) {
        return (nowNanos - nanos) / 1.0e9;
    }

    /**
     * @return true while the camera has a position for the robot: enough frames in a row saw
     *         the tags, the last of them no longer ago than
     *         {@link RobotConstants.Limelight#HOLD_SECONDS}
     */
    public boolean hasFix() {
        return RobotConstants.Limelight.ENABLED
                && goodFramesInRow >= Math.max(1, RobotConstants.Limelight.MIN_GOOD_FRAMES)
                && secondsSince(lastGoodNanos) <= RobotConstants.Limelight.HOLD_SECONDS;
    }

    /** @return how far the camera's position is from the odometry position, inches (0 without a fix) */
    public double getDisagreementInches() {
        return hasFix() ? Math.hypot(offsetX, offsetY) : 0.0;
    }

    /**
     * @return true while the camera's position may be used without anyone asking: there is a
     *         fix and it is no farther from odometry than
     *         {@link RobotConstants.Limelight#MAX_AUTO_CORRECTION_INCHES}
     */
    public boolean isTrusted() {
        return hasFix()
                && Math.hypot(offsetX, offsetY) <= RobotConstants.Limelight.MAX_AUTO_CORRECTION_INCHES;
    }

    /** The odometry pose moved to where the camera says the robot is. The heading is kept. */
    private Pose corrected(Pose odometryPose) {
        return new Pose(odometryPose.x() + offsetX, odometryPose.y() + offsetY,
                odometryPose.heading());
    }

    /**
     * For the relocalize button: the robot's pose with X and Y from the tags and the heading
     * from odometry.
     *
     * @return the pose to give the follower, or null when the camera has no position right now
     */
    public Pose relocalizedPose(Pose odometryPose) {
        return hasFix() ? corrected(odometryPose) : null;
    }

    /**
     * Call after the follower's pose was set to something new (relocalize, a reset button).
     * What the camera knew belonged to the old pose, so it starts again.
     *
     * @param note shown on the Driver Station for a few seconds, or null
     */
    public void onPoseReset(String note) {
        historyCount = 0;
        historyNext = 0;
        goodFramesInRow = 0;
        offsetX = 0.0;
        offsetY = 0.0;
        tagPoseValid = false;
        if (note != null) {
            relocalizeNote = note;
            relocalizeNoteNanos = nowNanos;
        }
    }

    /** Shows a line about the relocalize button on the Driver Station for a few seconds. */
    public void setRelocalizeNote(String note) {
        relocalizeNote = note;
        relocalizeNoteNanos = nowNanos;
    }

    /** @return true while {@link #shooterPose(Pose)} is the camera's pose and not the odometry one */
    public boolean isUsedForRpm() {
        return RobotConstants.Limelight.RPM_FROM_CAMERA_ENABLED && isTrusted();
    }

    /**
     * The pose to read the RPM table with. While the tags are in view it is the camera's, so
     * the distance to the hive is the camera's distance. Otherwise it is the odometry pose.
     */
    public Pose shooterPose(Pose odometryPose) {
        return isUsedForRpm() ? corrected(odometryPose) : odometryPose;
    }

    /**
     * The correction to add to the turret's aim, degrees (+ = counterclockwise). It is the
     * difference between the direction to the target from where the camera says the robot is
     * and from where odometry says it is, never more than
     * {@link RobotConstants.Limelight#MAX_TURRET_TRIM_DEG}. It follows the camera smoothly and
     * fades to zero when the tags are lost, so the turret never jumps. Call once per loop.
     *
     * @param odometryPose the follower's pose
     * @param targetX      field X the turret aims at, Pedro inches
     * @param targetY      field Y the turret aims at
     */
    public double turretTrimDegrees(Pose odometryPose, double targetX, double targetY) {
        double wanted = 0.0;
        if (RobotConstants.Limelight.TURRET_TRIM_ENABLED && isTrusted()) {
            double cosH = Math.cos(odometryPose.heading());
            double sinH = Math.sin(odometryPose.heading());
            double pivotX = odometryPose.x() + RobotConstants.Turret.OFFSET_X_INCHES * cosH
                    - RobotConstants.Turret.OFFSET_Y_INCHES * sinH;
            double pivotY = odometryPose.y() + RobotConstants.Turret.OFFSET_X_INCHES * sinH
                    + RobotConstants.Turret.OFFSET_Y_INCHES * cosH;
            double fromOdometry = Math.atan2(targetY - pivotY, targetX - pivotX);
            double fromCamera = Math.atan2(targetY - (pivotY + offsetY), targetX - (pivotX + offsetX));
            double limit = Math.abs(RobotConstants.Limelight.MAX_TURRET_TRIM_DEG);
            wanted = Math.max(-limit, Math.min(limit,
                    Math.toDegrees(AngleUnit.normalizeRadians(fromCamera - fromOdometry))));
        }
        double seconds = (nowNanos - trimNanos) / 1.0e9;
        trimNanos = nowNanos;
        double smooth = RobotConstants.Limelight.TRIM_SMOOTH_SECONDS;
        double share = smooth > 0.0 && seconds >= 0.0 ? 1.0 - Math.exp(-seconds / smooth) : 1.0;
        trimDegrees += share * (wanted - trimDegrees);
        return trimDegrees;
    }

    // ---- Driver Station ----

    private String missingText() {
        if (!RobotConstants.Limelight.ENABLED) {
            return "OFF (Limelight.ENABLED is false)";
        }
        if (limelight == null) {
            return "NOT IN THE ROBOT CONFIGURATION (add a Limelight 3A named '"
                    + RobotConstants.Limelight.NAME + "')";
        }
        if (!limelight.isConnected()) {
            return "NOT ANSWERING (check its USB cable)";
        }
        return null;
    }

    /** Why there is no position from the camera right now, for the Driver Station. */
    private String noFixReason() {
        if (!frameNote.isEmpty()) {
            return frameNote;
        }
        return goodFramesInRow > 0 ? "tags just came into view" : "no new camera frame";
    }

    /** One line for an init screen that must not move anything: is the camera there and answering. */
    public void addInitStatus(Telemetry telemetry) {
        String missing = missingText();
        telemetry.addData("Limelight", missing != null ? missing
                : "connected. After Play: G1 Share = relocalize from the hive tags");
    }

    /**
     * Driver Station lines for the driving screen.
     *
     * @param odometryPose the follower's pose
     */
    public void addTelemetry(Telemetry telemetry, Pose odometryPose) {
        String missing = missingText();
        if (missing != null) {
            telemetry.addData("Limelight", missing);
            return;
        }
        String facing = !RobotConstants.Limelight.SERVO_ENABLED
                ? "servo OFF (Limelight.SERVO_ENABLED), taken as FORWARD"
                : servo == null ? "NO SERVO '" + RobotConstants.Limelight.SERVO + "' in the configuration"
                : facingBackward ? "looking BACKWARD" : "looking FORWARD";
        if (hasFix()) {
            Pose seen = corrected(odometryPose);
            telemetry.addData("Limelight", "tags %s, %s", lastFix != null ? lastFix.tagIds : "", facing);
            telemetry.addData("Limelight pose", "(%.1f, %.1f), odometry (%.1f, %.1f), %.1f in apart",
                    seen.x(), seen.y(), odometryPose.x(), odometryPose.y(),
                    Math.hypot(offsetX, offsetY));
            if (!isTrusted()) {
                telemetry.addLine(String.format(Locale.US,
                        "!! LIMELIGHT AND ODOMETRY ARE %.0f IN APART (more than %.0f): turret trim and"
                                + " camera RPM are off. If the camera is right, press G1 Share."
                                + " If not, check the values in RobotConstants.Limelight.",
                        Math.hypot(offsetX, offsetY),
                        RobotConstants.Limelight.MAX_AUTO_CORRECTION_INCHES));
            }
        } else {
            telemetry.addData("Limelight", "NO TAG (%s), %s", noFixReason(), facing);
        }
        telemetry.addData("Limelight turret trim", "%+.1f deg%s", trimDegrees,
                !RobotConstants.Limelight.TURRET_TRIM_ENABLED ? " (OFF)"
                        : isTrusted() ? "" : " (odometry alone)");
        if (lastFix != null && !Double.isNaN(lastFix.pitchFromTagsDegrees)) {
            telemetry.addData("Limelight pitch",
                    "tags say %.1f deg, set to %.1f (cell of tags %d to %d is %s; %.1f if it were %s)",
                    lastFix.pitchFromTagsDegrees,
                    facingBackward ? RobotConstants.Limelight.BACKWARD_PITCH_DEG
                            : RobotConstants.Limelight.FORWARD_PITCH_DEG,
                    lastFix.stripFirstId, lastFix.stripFirstId + 3,
                    lastFix.cellUp ? "UP" : "DOWN", lastFix.otherPitchDegrees,
                    lastFix.cellUp ? "down" : "up");
        }
        if (lastFix != null && !Double.isNaN(lastFix.rangeRatio)) {
            // Two ways to the same distance: the Limelight's own, and the spacing of the tags.
            double percent = 100.0 * (lastFix.rangeRatio - 1.0);
            telemetry.addData("Limelight distance check", Math.abs(percent) <= DISTANCE_CHECK_PERCENT
                    ? "%+.0f %% (fine)"
                    : "%+.0f %%: the Limelight's tag distances do not fit the tag spacing."
                            + " Check the marker size (82.55 mm) in its pipeline", percent);
        }
        if (tagPoseValid) {
            telemetry.addData("Limelight tag heading", "%.1f deg (Pinpoint %.1f)",
                    Math.toDegrees(tagPoseHeadingRad), Math.toDegrees(odometryPose.heading()));
        }
        if (!relocalizeNote.isEmpty() && secondsSince(relocalizeNoteNanos) <= NOTE_SECONDS) {
            telemetry.addData("Limelight relocalize", relocalizeNote);
        }
    }

    /**
     * Start of auto check, for an autonomous init screen. Reads the camera, compares where it
     * sees the robot with the configured start pose and shows OK, WARNING or NO TAG with the
     * X, Y and heading errors (camera minus configured).
     *
     * <p>It only reports. The pose is not changed and Play is not held up, whatever it shows.
     * Call every pass of the init loop, before {@code telemetry.update()}. It also points the
     * camera at the hive, which is what moves the camera servo before Play.
     *
     * @param start the start pose the auto is configured with (the pose the follower was given)
     */
    public void addStartCheck(Telemetry telemetry, Pose start) {
        if (!RobotConstants.Limelight.START_CHECK_ENABLED) {
            telemetry.addData("Start check", "OFF (Limelight.START_CHECK_ENABLED is false)");
            return;
        }
        // The hive side on the robot's half of the field, as the turret picks it.
        boolean top = start.y() >= RobotConstants.Turret.SIDE_SWITCH_Y_INCHES;
        update(start,
                top ? RobotConstants.Turret.TOP_TARGET_X_INCHES : RobotConstants.Turret.BOTTOM_TARGET_X_INCHES,
                top ? RobotConstants.Turret.TOP_TARGET_Y_INCHES : RobotConstants.Turret.BOTTOM_TARGET_Y_INCHES);

        String missing = missingText();
        if (missing != null) {
            telemetry.addData("Start check", "NO TAG: Limelight " + missing);
            return;
        }
        if (!hasFix()) {
            telemetry.addData("Start check", "NO TAG (%s)", noFixReason());
            telemetry.addLine("  The start pose could not be checked. Play still works.");
            return;
        }

        // With two tags far enough apart the camera gives the heading too, and then X and Y
        // do not lean on the configured heading. With less, X and Y are worked out as if the
        // heading were right and the heading itself cannot be checked.
        boolean headingKnown = tagPoseValid;
        double errorX = headingKnown ? tagPoseX - start.x() : offsetX;
        double errorY = headingKnown ? tagPoseY - start.y() : offsetY;
        double errorHeadingDeg = headingKnown
                ? Math.toDegrees(AngleUnit.normalizeRadians(tagPoseHeadingRad - start.heading()))
                : 0.0;
        boolean ok = Math.abs(errorX) <= RobotConstants.Limelight.START_OK_INCHES
                && Math.abs(errorY) <= RobotConstants.Limelight.START_OK_INCHES
                && Math.abs(errorHeadingDeg) <= RobotConstants.Limelight.START_OK_HEADING_DEG;

        String tagIds = lastFix != null ? lastFix.tagIds : "";
        telemetry.addData("Start check", ok ? "OK" : "WARNING: the robot is not where this auto starts");
        if (headingKnown) {
            telemetry.addData("Start error X / Y / Heading", "%+.1f in / %+.1f in / %+.1f deg",
                    errorX, errorY, errorHeadingDeg);
            telemetry.addData("  camera sees the robot at", "(%.1f, %.1f) facing %.1f deg, tags %s",
                    start.x() + errorX, start.y() + errorY,
                    Math.toDegrees(start.heading()) + errorHeadingDeg, tagIds);
        } else {
            telemetry.addData("Start error X / Y / Heading",
                    "%+.1f in / %+.1f in / not known (needs two tags %.0f in apart)",
                    errorX, errorY, RobotConstants.Limelight.MIN_HEADING_BASELINE_INCHES);
            telemetry.addData("  camera sees the robot at", "(%.1f, %.1f), tags %s",
                    start.x() + errorX, start.y() + errorY, tagIds);
        }
        telemetry.addLine("  Warning only: the pose is not changed and Play is not held up.");
    }
}
