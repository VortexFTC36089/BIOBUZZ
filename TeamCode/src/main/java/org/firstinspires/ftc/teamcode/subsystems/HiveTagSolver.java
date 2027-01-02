package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.RobotConstants;

import java.util.List;

/**
 * Works out where the robot is from the hive AprilTags a camera sees. Math only: it touches no
 * hardware, so it can be run and tested on a PC. {@link LimelightSubsystem} feeds it.
 *
 * <h3>The tags (manual TU13, sections 9.6 and 9.9)</h3>
 * Every hive CELL has a strip of four 3.25 in tags on its underside, facing down at the tiles:
 * IDs 30 to 33 under the red cell far from the audience, 34 to 37 under the red cell on the
 * audience side, 38 to 41 under the blue audience cell and 42 to 45 under the blue far cell.
 * A tag's X on the field never changes. Its height and its Y DO change when the hive tips:
 * the tags of a cell that is up are about 50 in above the tiles, those of a cell that is down
 * about 36 in. The numbers are in {@link RobotConstants.Limelight}.
 *
 * <h3>How one camera frame becomes a position</h3>
 * For every tag the camera gives the direction it sees the tag in (tx and ty, degrees right
 * of and above the middle of the picture) and the straight-line distance to it (from the size
 * of the tag in the picture).
 * <ol>
 *   <li>Up or down. Tags at a known height fix how far above level the camera must be
 *       looking, once it is known how far away they are. With two or more tags of a strip
 *       that are far enough apart, "how far away" comes from how far apart they look in the
 *       picture (their real spacing is known), so the Limelight's own distance and the tag
 *       size typed into it do not matter. With one tag it comes from the Limelight's distance
 *       to that tag. The pitch is worked out for "cell up" and for "cell down"; the one that
 *       agrees with the camera's real pitch is taken. If neither agrees within
 *       {@link RobotConstants.Limelight#PITCH_TOLERANCE_DEG} the strip is not used. It is
 *       not used either when BOTH agree: from very far away an up cell and a down cell look
 *       alike, and a guess could be a foot wrong.</li>
 *   <li>Place the tags around the robot. With the pitch from step 1 and the tag height, each
 *       tag's direction gives how far in front of the robot and how far to its left the tag
 *       is. Because the pitch came from the tags themselves, a camera that is set a few
 *       degrees off does not shift the result.</li>
 *   <li>Robot position. The tags' places on the field are known, so the robot is at "tag on
 *       the field" minus "tag as seen from the robot", turned by the robot's heading. The
 *       heading is the one passed in (from the Pinpoint).</li>
 *   <li>Heading from the tags. With two or more tags far enough apart, the way the strip
 *       lies in the picture also gives the robot's heading, with no help from the Pinpoint.
 *       The start of auto check uses it.</li>
 * </ol>
 */
public final class HiveTagSolver {

    public static final int FIRST_TAG_ID = 30;
    public static final int LAST_TAG_ID = 45;

    private static final int TAGS_PER_CLUSTER = 4;
    private static final int CLUSTER_COUNT = 4;

    /** A measured distance may be this much too short for the tag's height before the tag is dropped. */
    private static final double SINE_SLACK = 0.03;
    /** The pitch that fits the tag spacing is looked for this far either side of the configured pitch. */
    private static final double SPACING_SEARCH_RAD = Math.toRadians(20.0);
    private static final int SPACING_SEARCH_STEPS = 40;

    private HiveTagSolver() {
        // Utility class.
    }

    /** One AprilTag as the camera saw it in one frame. */
    public static final class Sighting {
        public final int id;
        /** Degrees the tag is to the RIGHT of the middle of the picture. */
        public final double txDegrees;
        /** Degrees the tag is ABOVE the middle of the picture. */
        public final double tyDegrees;
        /** Straight-line distance from the lens to the middle of the tag, inches. 0 = not known. */
        public final double rangeInches;

        public Sighting(int id, double txDegrees, double tyDegrees, double rangeInches) {
            this.id = id;
            this.txDegrees = txDegrees;
            this.tyDegrees = tyDegrees;
            this.rangeInches = rangeInches;
        }
    }

    /** Where the camera lens is on the robot and which way it looks. */
    public static final class Camera {
        /** Lens in front of the robot center, inches. */
        public final double xInches;
        /** Lens left of the robot center, inches. */
        public final double yInches;
        /** Lens above the tiles, inches. */
        public final double heightInches;
        /** 0 = level looking forward, 90 = straight up, 180 = level looking backward. */
        public final double pitchDegrees;
        /** Turned left of straight ahead, degrees. */
        public final double yawDegrees;
        /** Tilted sideways, degrees. */
        public final double rollDegrees;

        public Camera(double xInches, double yInches, double heightInches,
                      double pitchDegrees, double yawDegrees, double rollDegrees) {
            this.xInches = xInches;
            this.yInches = yInches;
            this.heightInches = heightInches;
            this.pitchDegrees = pitchDegrees;
            this.yawDegrees = yawDegrees;
            this.rollDegrees = rollDegrees;
        }
    }

    /** What one camera frame says about the robot. */
    public static final class Fix {
        /** False when no position could be worked out; {@link #problem} then says why. */
        public boolean valid;
        public String problem = "";

        /** Tags used, and their IDs for the Driver Station. */
        public int tagCount;
        public String tagIds = "";

        /** Robot center on the field (Pedro inches), using the heading that was passed in. */
        public double x;
        public double y;

        /** True when the tags were far enough apart to give a heading of their own. */
        public boolean hasTagHeading;
        /** Robot heading from the tags alone, radians, and the position that goes with it. */
        public double tagHeadingRad;
        public double tagX;
        public double tagY;
        /** Greatest distance between two of the tags used, inches. */
        public double baselineInches;

        // The strip with the most tags in view:
        /** Camera pitch the tags ask for, degrees. Compare with the configured pitch. */
        public double pitchFromTagsDegrees = Double.NaN;
        /** The pitch the tags would ask for if the cell were in its other position. */
        public double otherPitchDegrees = Double.NaN;
        /** Lowest tag ID of that strip (30, 34, 38 or 42). */
        public int stripFirstId;
        /** True if that cell is tipped up. */
        public boolean cellUp;
        /** True if that pitch came from the spacing of the tags, false if from the Limelight's distance. */
        public boolean pitchFromSpacing;
        /**
         * The Limelight's own tag distances divided by the distances the tag spacing gives,
         * averaged. 1 = they agree. NaN when there is nothing to compare (one tag, or no
         * distances). Far from 1 = the tag size typed into the Limelight is wrong.
         */
        public double rangeRatio = Double.NaN;

        /** Average distance along the floor from the lens to the tags used, inches. */
        public double floorDistanceInches;
        /** Direction of the tags from the robot center, degrees left of straight ahead. */
        public double bearingDegrees;
    }

    /** @return true for the 16 tags under the hive cells */
    public static boolean isHiveTag(int id) {
        return id >= FIRST_TAG_ID && id <= LAST_TAG_ID;
    }

    /** Strip number 0 to 3: red far, red audience, blue audience, blue far. */
    private static int clusterOf(int id) {
        return (id - FIRST_TAG_ID) / TAGS_PER_CLUSTER;
    }

    /** @return true for a tag on the top half of the field (Y above the hive's pivot line) */
    public static boolean isTopSide(int id) {
        int cluster = clusterOf(id);
        return cluster == 0 || cluster == 3;
    }

    /** @return field X of a tag, Pedro inches. The same whichever way the hive is tipped. */
    public static double tagX(int id) {
        double hiveX = clusterOf(id) <= 1
                ? RobotConstants.Limelight.RED_HIVE_X_INCHES
                : RobotConstants.Limelight.BLUE_HIVE_X_INCHES;
        double outer = RobotConstants.Limelight.TAG_OUTER_INCHES;
        double inner = RobotConstants.Limelight.TAG_INNER_INCHES;
        // Seen from above, the audience strips count up from left to right (34 35 36 37) and
        // the far strips count down (33 32 31 30): manual figure 9-17.
        double[] leftToRight = {-outer, -inner, inner, outer};
        int place = (id - FIRST_TAG_ID) % TAGS_PER_CLUSTER;
        return hiveX + (isTopSide(id) ? -leftToRight[place] : leftToRight[place]);
    }

    /** @return field Y of a tag, Pedro inches, for its cell tipped up or down */
    public static double tagY(int id, boolean cellUp) {
        double fromCenter = cellUp
                ? RobotConstants.Limelight.UP_CELL_TAG_FROM_CENTER_INCHES
                : RobotConstants.Limelight.DOWN_CELL_TAG_FROM_CENTER_INCHES;
        double center = RobotConstants.Limelight.HIVE_CENTER_Y_INCHES;
        return isTopSide(id) ? center + fromCenter : center - fromCenter;
    }

    /** @return height of a tag's middle above the tiles, inches, for its cell tipped up or down */
    public static double tagHeight(boolean cellUp) {
        return cellUp
                ? RobotConstants.Limelight.UP_CELL_TAG_HEIGHT_INCHES
                : RobotConstants.Limelight.DOWN_CELL_TAG_HEIGHT_INCHES;
    }

    /**
     * Works out the robot's place on the field from one camera frame.
     *
     * @param sightings  every tag in the frame (other IDs than the hive's are skipped)
     * @param camera     where the camera is on the robot right now
     * @param headingRad the robot's heading from odometry, radians
     * @return the result; check {@link Fix#valid}
     */
    public static Fix solve(List<Sighting> sightings, Camera camera, double headingRad) {
        Fix fix = new Fix();
        int capacity = sightings.size();
        double[] fieldX = new double[capacity];
        double[] fieldY = new double[capacity];
        double[] robotForward = new double[capacity];
        double[] robotLeft = new double[capacity];
        int used = 0;

        boolean sawHiveTag = false;
        boolean sawMeasure = false;
        int mostTags = 0;
        double floorDistanceSum = 0.0;
        double ratioSum = 0.0;
        int ratioCount = 0;
        StringBuilder ids = new StringBuilder();
        String pitchProblem = "";

        double pitchRad = Math.toRadians(camera.pitchDegrees);
        double yawRad = Math.toRadians(camera.yawDegrees);
        double cosYaw = Math.cos(yawRad);
        double sinYaw = Math.sin(yawRad);

        double tolerance = Math.toRadians(RobotConstants.Limelight.PITCH_TOLERANCE_DEG);
        double minSpacing = RobotConstants.Limelight.MIN_HEADING_BASELINE_INCHES;
        boolean spreadStripInView = false;
        for (int cluster = 0; cluster < CLUSTER_COUNT; cluster++) {
            spreadStripInView |= widestSpacing(sightings, cluster) >= minSpacing;
        }

        // The tags of the strip being worked on: ID, direction {right, up} and measured distance.
        int[] stripId = new int[capacity];
        double[] stripRight = new double[capacity];
        double[] stripUp = new double[capacity];
        double[] stripRange = new double[capacity];

        for (int cluster = 0; cluster < CLUSTER_COUNT; cluster++) {
            int count = 0;
            int withRange = 0;
            for (Sighting sighting : sightings) {
                if (!isHiveTag(sighting.id) || clusterOf(sighting.id) != cluster) {
                    continue;
                }
                sawHiveTag = true;
                double[] ray = rayOf(sighting, camera);
                stripId[count] = sighting.id;
                stripRight[count] = ray[0];
                stripUp[count] = ray[1];
                stripRange[count] = sighting.rangeInches > 0.0 ? sighting.rangeInches : 0.0;
                withRange += stripRange[count] > 0.0 ? 1 : 0;
                count++;
            }
            if (count == 0) {
                continue;
            }
            // Tags far enough apart: their spacing says how far away they are. Otherwise the
            // Limelight's own distance has to. A frame that has a well spread strip is worked
            // out from well spread strips only.
            boolean bySpacing = widestSpacing(sightings, cluster) >= minSpacing;
            if ((spreadStripInView && !bySpacing) || (!bySpacing && withRange == 0)) {
                continue;
            }
            sawMeasure = true;

            // Step 1: is this cell up or down? For each of the two, the pitch the camera would
            // need. The Limelight's distances tell the two apart best, so they decide when
            // there are any. The spacing gives the pitch to go on with when there is enough.
            boolean hasRange = withRange > 0;
            double spacingIfUp = bySpacing
                    ? pitchFromSpacing(stripId, stripRight, stripUp, count, camera, true) : Double.NaN;
            double spacingIfDown = bySpacing
                    ? pitchFromSpacing(stripId, stripRight, stripUp, count, camera, false) : Double.NaN;
            double rangeIfUp = hasRange
                    ? pitchFromRange(stripRight, stripUp, stripRange, count, camera, true) : Double.NaN;
            double rangeIfDown = hasRange
                    ? pitchFromRange(stripRight, stripUp, stripRange, count, camera, false) : Double.NaN;
            double missIfUp = pitchMiss(hasRange ? rangeIfUp : spacingIfUp, pitchRad);
            double missIfDown = pitchMiss(hasRange ? rangeIfDown : spacingIfDown, pitchRad);
            boolean cellUp = missIfUp <= missIfDown;
            double clusterPitch = bySpacing ? (cellUp ? spacingIfUp : spacingIfDown)
                    : (cellUp ? rangeIfUp : rangeIfDown);
            double otherPitch = bySpacing ? (cellUp ? spacingIfDown : spacingIfUp)
                    : (cellUp ? rangeIfDown : rangeIfUp);
            double miss = pitchMiss(clusterPitch, pitchRad);
            if (count > mostTags) {
                mostTags = count;
                fix.stripFirstId = FIRST_TAG_ID + cluster * TAGS_PER_CLUSTER;
                fix.cellUp = cellUp;
                fix.pitchFromSpacing = bySpacing;
                fix.pitchFromTagsDegrees = Math.toDegrees(clusterPitch);
                fix.otherPitchDegrees = Math.toDegrees(otherPitch);
            }
            if (!(miss <= tolerance)) {
                pitchProblem = miss == Double.MAX_VALUE
                        ? "the tags do not fit the tag heights (check the camera height and pitch)"
                        : String.format(java.util.Locale.US,
                                "tags say the camera pitch is %.1f deg, it is set to %.1f",
                                Math.toDegrees(clusterPitch), camera.pitchDegrees);
                continue;
            }
            if (Math.max(missIfUp, missIfDown) <= tolerance) {
                // Both fit the camera: from here a cell that is up looks like one that is down.
                pitchProblem = "cannot tell if the cell is up or down (tags too far away)";
                continue;
            }

            // Step 2: place every tag of this strip around the robot.
            double rise = tagHeight(cellUp) - camera.heightInches;
            double cosPitch = Math.cos(clusterPitch);
            double sinPitch = Math.sin(clusterPitch);
            for (int i = 0; i < count; i++) {
                // The ray (right, up, 1) in the camera's own frame, turned level.
                double up = stripUp[i] * cosPitch + sinPitch;
                double ahead = cosPitch - stripUp[i] * sinPitch;
                if (!(Math.abs(up) > 1.0e-3)) {
                    continue;
                }
                double scale = rise / up;
                if (!(scale > 0.0) || Double.isNaN(stripRight[i]) || Double.isInfinite(scale)) {
                    continue;
                }
                double cameraAhead = scale * ahead;
                double cameraLeft = -scale * stripRight[i];
                fieldX[used] = tagX(stripId[i]);
                fieldY[used] = tagY(stripId[i], cellUp);
                robotForward[used] = camera.xInches + cameraAhead * cosYaw - cameraLeft * sinYaw;
                robotLeft[used] = camera.yInches + cameraAhead * sinYaw + cameraLeft * cosYaw;
                floorDistanceSum += Math.hypot(cameraAhead, cameraLeft);
                if (bySpacing && stripRange[i] > 0.0) {
                    // Lens to tag as the spacing has it, against what the Limelight measured.
                    ratioSum += stripRange[i] / (scale * Math.sqrt(
                            stripRight[i] * stripRight[i] + stripUp[i] * stripUp[i] + 1.0));
                    ratioCount++;
                }
                if (ids.length() > 0) {
                    ids.append(' ');
                }
                ids.append(stripId[i]);
                used++;
            }
        }
        if (ratioCount > 0) {
            fix.rangeRatio = ratioSum / ratioCount;
        }

        if (used == 0) {
            fix.problem = !sawHiveTag ? "no hive tag in view"
                    : !sawMeasure ? "too few tags in view and no distance (turn on Full 3D in the Limelight pipeline)"
                    : !pitchProblem.isEmpty() ? pitchProblem
                    : "tags in view but none could be placed";
            return fix;
        }

        // Step 3: robot = tags on the field minus tags as seen from the robot, turned by the heading.
        double meanFieldX = 0.0;
        double meanFieldY = 0.0;
        double meanForward = 0.0;
        double meanLeft = 0.0;
        for (int i = 0; i < used; i++) {
            meanFieldX += fieldX[i] / used;
            meanFieldY += fieldY[i] / used;
            meanForward += robotForward[i] / used;
            meanLeft += robotLeft[i] / used;
        }
        double cosH = Math.cos(headingRad);
        double sinH = Math.sin(headingRad);
        fix.x = meanFieldX - (meanForward * cosH - meanLeft * sinH);
        fix.y = meanFieldY - (meanForward * sinH + meanLeft * cosH);
        fix.valid = true;
        fix.tagCount = used;
        fix.tagIds = ids.toString();
        fix.floorDistanceInches = floorDistanceSum / used;
        fix.bearingDegrees = Math.toDegrees(Math.atan2(meanLeft, meanForward));

        // Step 4: the heading that turns the tags as seen from the robot onto the tags on the field.
        double dot = 0.0;
        double cross = 0.0;
        double baseline = 0.0;
        for (int i = 0; i < used; i++) {
            double robotF = robotForward[i] - meanForward;
            double robotL = robotLeft[i] - meanLeft;
            double fieldDx = fieldX[i] - meanFieldX;
            double fieldDy = fieldY[i] - meanFieldY;
            dot += robotF * fieldDx + robotL * fieldDy;
            cross += robotF * fieldDy - robotL * fieldDx;
            for (int j = i + 1; j < used; j++) {
                baseline = Math.max(baseline,
                        Math.hypot(fieldX[i] - fieldX[j], fieldY[i] - fieldY[j]));
            }
        }
        fix.baselineInches = baseline;
        if (baseline >= RobotConstants.Limelight.MIN_HEADING_BASELINE_INCHES
                && (dot != 0.0 || cross != 0.0)) {
            fix.hasTagHeading = true;
            fix.tagHeadingRad = Math.atan2(cross, dot);
            double cosT = Math.cos(fix.tagHeadingRad);
            double sinT = Math.sin(fix.tagHeadingRad);
            fix.tagX = meanFieldX - (meanForward * cosT - meanLeft * sinT);
            fix.tagY = meanFieldY - (meanForward * sinT + meanLeft * cosT);
        }
        return fix;
    }

    /** @return how far a pitch is from the configured one, radians; a huge number for "no pitch fits" */
    private static double pitchMiss(double pitch, double configured) {
        return Double.isNaN(pitch) ? Double.MAX_VALUE : Math.abs(pitch - configured);
    }

    /** @return the real distance between the two tags of a strip in the frame that are farthest apart, inches */
    private static double widestSpacing(List<Sighting> sightings, int cluster) {
        double lowest = Double.MAX_VALUE;
        double highest = -Double.MAX_VALUE;
        for (Sighting sighting : sightings) {
            if (isHiveTag(sighting.id) && clusterOf(sighting.id) == cluster) {
                double x = tagX(sighting.id);
                lowest = Math.min(lowest, x);
                highest = Math.max(highest, x);
            }
        }
        return highest > lowest ? highest - lowest : 0.0;
    }

    /**
     * The camera pitch (radians) at which the tags of one strip, at the height of a cell that
     * is up or down, come out as far apart as they really are. Only the directions the tags
     * are seen in are used, not the Limelight's distances.
     *
     * <p>Tipping the camera up moves every tag it is placed at closer, and so closer together,
     * which makes "placed spacing minus real spacing" run one way only. The pitch where it is
     * zero is found by halving the search range again and again.
     *
     * @return the pitch, or NaN when no pitch near the configured one fits
     */
    private static double pitchFromSpacing(int[] id, double[] right, double[] up, int count,
                                           Camera camera, boolean cellUp) {
        double rise = tagHeight(cellUp) - camera.heightInches;
        double configured = Math.toRadians(camera.pitchDegrees);
        double low = configured - SPACING_SEARCH_RAD;
        double high = configured + SPACING_SEARCH_RAD;
        double missLow = spacingMiss(id, right, up, count, rise, low);
        double missHigh = spacingMiss(id, right, up, count, rise, high);
        if (!(missLow * missHigh < 0.0)) {
            return Double.NaN;
        }
        for (int step = 0; step < SPACING_SEARCH_STEPS; step++) {
            double middle = 0.5 * (low + high);
            double miss = spacingMiss(id, right, up, count, rise, middle);
            if (Double.isNaN(miss)) {
                return Double.NaN;
            }
            if ((miss < 0.0) == (missLow < 0.0)) {
                low = middle;
                missLow = miss;
            } else {
                high = middle;
            }
        }
        return 0.5 * (low + high);
    }

    /**
     * For one pitch: how much farther apart the strip's tags come out than they really are,
     * inches, added up over every pair (wide pairs count more). Positive infinity when the
     * pitch puts a tag at or below level, which is "infinitely far away".
     */
    private static double spacingMiss(int[] id, double[] right, double[] up, int count,
                                      double rise, double pitch) {
        if (!(rise > 0.0)) {
            return Double.NaN;
        }
        double cosPitch = Math.cos(pitch);
        double sinPitch = Math.sin(pitch);
        double sum = 0.0;
        for (int i = 0; i < count; i++) {
            double upI = up[i] * cosPitch + sinPitch;
            if (Double.isNaN(upI) || Double.isNaN(right[i])) {
                return Double.NaN;
            }
            if (!(upI > 1.0e-6)) {
                return Double.POSITIVE_INFINITY;
            }
            double aheadI = rise * (cosPitch - up[i] * sinPitch) / upI;
            double leftI = -rise * right[i] / upI;
            for (int j = i + 1; j < count; j++) {
                double upJ = up[j] * cosPitch + sinPitch;
                if (Double.isNaN(upJ) || Double.isNaN(right[j])) {
                    return Double.NaN;
                }
                if (!(upJ > 1.0e-6)) {
                    return Double.POSITIVE_INFINITY;
                }
                double aheadJ = rise * (cosPitch - up[j] * sinPitch) / upJ;
                double leftJ = -rise * right[j] / upJ;
                double real = Math.abs(tagX(id[i]) - tagX(id[j]));
                sum += real * (Math.hypot(aheadI - aheadJ, leftI - leftJ) - real);
            }
        }
        return sum;
    }

    /**
     * The camera pitch (radians) at which the tags of one strip, at the height of a cell that
     * is up or down, would be seen at the distances the Limelight measured. Average over the
     * strip's tags that have a distance.
     *
     * @return the pitch, or NaN when a tag cannot be at that height at its measured distance
     */
    private static double pitchFromRange(double[] right, double[] up, double[] range, int count,
                                         Camera camera, boolean cellUp) {
        double rise = tagHeight(cellUp) - camera.heightInches;
        double configured = Math.toRadians(camera.pitchDegrees);
        double sum = 0.0;
        int used = 0;
        for (int i = 0; i < count; i++) {
            if (!(range[i] > 0.0)) {
                continue;
            }
            double length = Math.sqrt(right[i] * right[i] + up[i] * up[i] + 1.0);
            // The tag is "rise" above the lens: range * (ray's up part, turned level) = rise,
            // which works out to sin(pitch + atan(up)) = the value below.
            double sine = rise * length / (range[i] * Math.sqrt(1.0 + up[i] * up[i]));
            if (!(Math.abs(sine) <= 1.0 + SINE_SLACK)) {
                return Double.NaN;
            }
            sine = Math.max(-1.0, Math.min(1.0, sine));
            double lift = Math.atan(up[i]);
            // Two pitches give that sine: one looking forward, one tipped over the top.
            double forwardPitch = Math.asin(sine) - lift;
            double overTopPitch = Math.PI - Math.asin(sine) - lift;
            sum += Math.abs(forwardPitch - configured) <= Math.abs(overTopPitch - configured)
                    ? forwardPitch : overTopPitch;
            used++;
        }
        return used == 0 ? Double.NaN : sum / used;
    }

    /**
     * Direction of a tag in the camera's own frame as {right, up} for 1 unit straight out of
     * the lens, with the camera's sideways tilt taken out.
     */
    private static double[] rayOf(Sighting sighting, Camera camera) {
        double right = Math.tan(Math.toRadians(sighting.txDegrees));
        double up = Math.tan(Math.toRadians(sighting.tyDegrees));
        double rollRad = Math.toRadians(camera.rollDegrees);
        double cosRoll = Math.cos(rollRad);
        double sinRoll = Math.sin(rollRad);
        return new double[] {
                right * cosRoll - up * sinRoll,
                right * sinRoll + up * cosRoll,
        };
    }
}
