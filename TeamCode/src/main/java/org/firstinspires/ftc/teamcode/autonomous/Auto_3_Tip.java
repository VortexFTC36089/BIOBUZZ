package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.misc.RobotBlackboard;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LimelightSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Autonomous(name = "3_tip_Auto", group = "Autonomous",
        preselectTeleOp = RobotConstants.OpModeNames.TELEOP_AFTER_AUTO)
public class Auto_3_Tip extends LinearOpMode {

    /**
     * The shots of this auto, in order. Each has its own flywheel RPM, P and turret angle in
     * {@link RobotConstants.ThreeTipShots}. No RPM table, shooter calculator or turret table.
     */
    private enum ShotSpot {
        PRELOAD, TOP_SHOOT_1, TOP_SHOOT_2, BOTTOM_SHOOT_1, BOTTOM_SHOOT_2;

        double rpm() {
            switch (this) {
                case PRELOAD: return RobotConstants.ThreeTipShots.PRELOAD_RPM;
                case TOP_SHOOT_1: return RobotConstants.ThreeTipShots.TOP_SHOOT_1_RPM;
                case TOP_SHOOT_2: return RobotConstants.ThreeTipShots.TOP_SHOOT_2_RPM;
                case BOTTOM_SHOOT_1: return RobotConstants.ThreeTipShots.BOTTOM_SHOOT_1_RPM;
                default: return RobotConstants.ThreeTipShots.BOTTOM_SHOOT_2_RPM;
            }
        }

        double p() {
            switch (this) {
                case PRELOAD: return RobotConstants.ThreeTipShots.PRELOAD_P;
                case TOP_SHOOT_1: return RobotConstants.ThreeTipShots.TOP_SHOOT_1_P;
                case TOP_SHOOT_2: return RobotConstants.ThreeTipShots.TOP_SHOOT_2_P;
                case BOTTOM_SHOOT_1: return RobotConstants.ThreeTipShots.BOTTOM_SHOOT_1_P;
                default: return RobotConstants.ThreeTipShots.BOTTOM_SHOOT_2_P;
            }
        }

        double turretDeg() {
            switch (this) {
                case PRELOAD: return RobotConstants.ThreeTipShots.PRELOAD_TURRET_DEG;
                case TOP_SHOOT_1: return RobotConstants.ThreeTipShots.TOP_SHOOT_1_TURRET_DEG;
                case TOP_SHOOT_2: return RobotConstants.ThreeTipShots.TOP_SHOOT_2_TURRET_DEG;
                case BOTTOM_SHOOT_1: return RobotConstants.ThreeTipShots.BOTTOM_SHOOT_1_TURRET_DEG;
                default: return RobotConstants.ThreeTipShots.BOTTOM_SHOOT_2_TURRET_DEG;
            }
        }
    }

    /** The shot the flywheels and turret are set up for right now. */
    private ShotSpot nextShot = ShotSpot.PRELOAD;

    private Follower follower;
    private IntakeSubsystem intake;
    private OuttakeSubsystem outtake;
    private TurretSubsystem turret;
    private Servo flowerServo;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private Pose start;
    private Pose gOTOGARDEN;
    private Pose gOTOGARDENControl1;
    private Pose iNTAKEGARDEN;
    private Pose gOTOTOPANGLESHOOT1;
    private Pose gOTOTOPANGLESHOOT1Segment1Start;
    private Pose gOTOTOPANGLESHOOT1Segment1End;
    private Pose gOTOTOPANGLESHOOT1Segment3Start;
    private Pose gOTOTOPANGLESHOOT1Segment3End;
    private Pose gOTOTOPFLOWERStart;
    private Pose gOTOTOPFLOWER;
    private Pose iNTAKETOPFLOWER;
    private Pose gOTOTOPANGLESHOOT2Start;
    private Pose gOTOTOPANGLESHOOT2;
    private Pose gOTOTOPANGLESHOOT2Control1;
    private Pose gOTOLEFTFLOWER;
    private Pose gOTOLEFTFLOWERSegment2Start;
    private Pose gOTOLEFTFLOWERSegment2End;
    private Pose iNTAKELEFTFLOWER;
    private Pose gOTOBOTTOMANGLESHOOT1;
    private Pose gOTOBOTTOMANGLESHOOT1Segment1Start;
    private Pose gOTOBOTTOMANGLESHOOT1Segment1End;
    private Pose gOTOBOTTOMANGLESHOOT1Segment2Start;
    private Pose gOTOBOTTOMANGLESHOOT1Segment2End;
    private Pose gOTOALLIANCEPICKUPZONE;
    private Pose gOTOALLIANCEPICKUPZONESegment1Start;
    private Pose gOTOALLIANCEPICKUPZONESegment1End;
    private Pose gOTOALLIANCEPICKUPZONESegment3Start;
    private Pose gOTOALLIANCEPICKUPZONESegment3End;
    private Pose iNATKEALLIANCEPOLLEN;
    private Pose gOTOBOTTOMANGLESHOOT2;
    private Pose gOTOBOTTOMANGLESHOOT2Segment1Start;
    private Pose gOTOBOTTOMANGLESHOOT2Segment1End;
    private Pose gOTOBOTTOMANGLESHOOT2Segment3Start;
    private Pose gOTOBOTTOMANGLESHOOT2Segment3End;
    private Pose pARK;

    // The start pose last given to the follower, so an edit of it can be detected.
    private boolean startApplied = false;
    private double appliedStartX;
    private double appliedStartY;
    private double appliedStartHeadingDeg;

    /** Rebuilds every point from the live values in {@link RobotConstants.ThreeTipPoints} (Panels). */
    private void refreshPoints() {
        start = poseFactory.of(RobotConstants.ThreeTipPoints.START_X, RobotConstants.ThreeTipPoints.START_Y, RobotConstants.ThreeTipPoints.START_HEADING_DEG);
        gOTOGARDEN = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_GARDEN_X, RobotConstants.ThreeTipPoints.GO_TO_GARDEN_Y, RobotConstants.ThreeTipPoints.GO_TO_GARDEN_HEADING_DEG);
        gOTOGARDENControl1 = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_GARDEN_CONTROL_1_X, RobotConstants.ThreeTipPoints.GO_TO_GARDEN_CONTROL_1_Y, 0);
        iNTAKEGARDEN = poseFactory.of(RobotConstants.ThreeTipPoints.INTAKE_GARDEN_X, RobotConstants.ThreeTipPoints.INTAKE_GARDEN_Y, RobotConstants.ThreeTipPoints.INTAKE_GARDEN_HEADING_DEG);
        gOTOTOPANGLESHOOT1 = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_1_X, RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_1_Y, RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_1_HEADING_DEG);
        gOTOTOPANGLESHOOT1Segment1Start = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_1_START_X, RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_1_START_Y, RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_1_START_HEADING_DEG);
        gOTOTOPANGLESHOOT1Segment1End = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_1_END_X, RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_1_END_Y, RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_1_END_HEADING_DEG);
        gOTOTOPANGLESHOOT1Segment3Start = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_3_START_X, RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_3_START_Y, RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_3_START_HEADING_DEG);
        gOTOTOPANGLESHOOT1Segment3End = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_3_END_X, RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_3_END_Y, RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_1_SEGMENT_3_END_HEADING_DEG);
        gOTOTOPFLOWERStart = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_TOP_FLOWER_START_X, RobotConstants.ThreeTipPoints.GO_TO_TOP_FLOWER_START_Y, RobotConstants.ThreeTipPoints.GO_TO_TOP_FLOWER_START_HEADING_DEG);
        gOTOTOPFLOWER = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_TOP_FLOWER_X, RobotConstants.ThreeTipPoints.GO_TO_TOP_FLOWER_Y, RobotConstants.ThreeTipPoints.GO_TO_TOP_FLOWER_HEADING_DEG);
        iNTAKETOPFLOWER = poseFactory.of(RobotConstants.ThreeTipPoints.INTAKE_TOP_FLOWER_X, RobotConstants.ThreeTipPoints.INTAKE_TOP_FLOWER_Y, RobotConstants.ThreeTipPoints.INTAKE_TOP_FLOWER_HEADING_DEG);
        gOTOTOPANGLESHOOT2Start = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_2_START_X, RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_2_START_Y, RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_2_START_HEADING_DEG);
        gOTOTOPANGLESHOOT2 = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_2_X, RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_2_Y, RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_2_HEADING_DEG);
        gOTOTOPANGLESHOOT2Control1 = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_2_CONTROL_1_X, RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_2_CONTROL_1_Y, 0);
        gOTOLEFTFLOWER = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_LEFT_FLOWER_X, RobotConstants.ThreeTipPoints.GO_TO_LEFT_FLOWER_Y, RobotConstants.ThreeTipPoints.GO_TO_LEFT_FLOWER_HEADING_DEG);
        gOTOLEFTFLOWERSegment2Start = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_LEFT_FLOWER_SEGMENT_2_START_X, RobotConstants.ThreeTipPoints.GO_TO_LEFT_FLOWER_SEGMENT_2_START_Y, RobotConstants.ThreeTipPoints.GO_TO_LEFT_FLOWER_SEGMENT_2_START_HEADING_DEG);
        gOTOLEFTFLOWERSegment2End = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_LEFT_FLOWER_SEGMENT_2_END_X, RobotConstants.ThreeTipPoints.GO_TO_LEFT_FLOWER_SEGMENT_2_END_Y, RobotConstants.ThreeTipPoints.GO_TO_LEFT_FLOWER_SEGMENT_2_END_HEADING_DEG);
        iNTAKELEFTFLOWER = poseFactory.of(RobotConstants.ThreeTipPoints.INTAKE_LEFT_FLOWER_X, RobotConstants.ThreeTipPoints.INTAKE_LEFT_FLOWER_Y, RobotConstants.ThreeTipPoints.INTAKE_LEFT_FLOWER_HEADING_DEG);
        gOTOBOTTOMANGLESHOOT1 = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_1_X, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_1_Y, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_1_HEADING_DEG);
        gOTOBOTTOMANGLESHOOT1Segment1Start = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_1_START_X, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_1_START_Y, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_1_START_HEADING_DEG);
        gOTOBOTTOMANGLESHOOT1Segment1End = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_1_END_X, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_1_END_Y, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_1_END_HEADING_DEG);
        gOTOBOTTOMANGLESHOOT1Segment2Start = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_START_X, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_START_Y, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_START_HEADING_DEG);
        gOTOBOTTOMANGLESHOOT1Segment2End = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_END_X, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_END_Y, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_1_SEGMENT_2_END_HEADING_DEG);
        gOTOALLIANCEPICKUPZONE = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_ALLIANCE_PICK_UP_ZONE_X, RobotConstants.ThreeTipPoints.GO_TO_ALLIANCE_PICK_UP_ZONE_Y, RobotConstants.ThreeTipPoints.GO_TO_ALLIANCE_PICK_UP_ZONE_HEADING_DEG);
        gOTOALLIANCEPICKUPZONESegment1Start = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_1_START_X, RobotConstants.ThreeTipPoints.GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_1_START_Y, RobotConstants.ThreeTipPoints.GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_1_START_HEADING_DEG);
        gOTOALLIANCEPICKUPZONESegment1End = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_1_END_X, RobotConstants.ThreeTipPoints.GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_1_END_Y, RobotConstants.ThreeTipPoints.GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_1_END_HEADING_DEG);
        gOTOALLIANCEPICKUPZONESegment3Start = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_3_START_X, RobotConstants.ThreeTipPoints.GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_3_START_Y, RobotConstants.ThreeTipPoints.GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_3_START_HEADING_DEG);
        gOTOALLIANCEPICKUPZONESegment3End = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_3_END_X, RobotConstants.ThreeTipPoints.GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_3_END_Y, RobotConstants.ThreeTipPoints.GO_TO_ALLIANCE_PICK_UP_ZONE_SEGMENT_3_END_HEADING_DEG);
        iNATKEALLIANCEPOLLEN = poseFactory.of(RobotConstants.ThreeTipPoints.INTAKE_ALLIANCE_POLLEN_X, RobotConstants.ThreeTipPoints.INTAKE_ALLIANCE_POLLEN_Y, RobotConstants.ThreeTipPoints.INTAKE_ALLIANCE_POLLEN_HEADING_DEG);
        gOTOBOTTOMANGLESHOOT2 = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_2_X, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_2_Y, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_2_HEADING_DEG);
        gOTOBOTTOMANGLESHOOT2Segment1Start = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_START_X, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_START_Y, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_START_HEADING_DEG);
        gOTOBOTTOMANGLESHOOT2Segment1End = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_END_X, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_END_Y, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_1_END_HEADING_DEG);
        gOTOBOTTOMANGLESHOOT2Segment3Start = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_3_START_X, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_3_START_Y, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_3_START_HEADING_DEG);
        gOTOBOTTOMANGLESHOOT2Segment3End = poseFactory.of(RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_3_END_X, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_3_END_Y, RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_2_SEGMENT_3_END_HEADING_DEG);
        pARK = poseFactory.of(RobotConstants.ThreeTipPoints.PARK_X, RobotConstants.ThreeTipPoints.PARK_Y, RobotConstants.ThreeTipPoints.PARK_HEADING_DEG);
    }

    /**
     * Re-reads the points from Panels and, the first time and whenever the START values were
     * edited, gives the follower (and the TeleOp hand-off) the new start pose.
     */
    private void syncStartPose() {
        refreshPoints();
        if (!startApplied
                || RobotConstants.ThreeTipPoints.START_X != appliedStartX
                || RobotConstants.ThreeTipPoints.START_Y != appliedStartY
                || RobotConstants.ThreeTipPoints.START_HEADING_DEG != appliedStartHeadingDeg) {
            follower.setPose(start);
            follower.update();
            blackboard.put(RobotBlackboard.LAST_AUTO_POSE, start);
            appliedStartX = RobotConstants.ThreeTipPoints.START_X;
            appliedStartY = RobotConstants.ThreeTipPoints.START_Y;
            appliedStartHeadingDeg = RobotConstants.ThreeTipPoints.START_HEADING_DEG;
            startApplied = true;
        }
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                // Turret turns on and holds the preload shot's angle (fixed RPM, P and angle).
                turretOn(),
                shootBalls(),
                nextShotAt(ShotSpot.TOP_SHOOT_1),
                // Intake + transfer run with the gate closed until INTAKE_GARDEN is done.
                runIntakeAndTransfer(),
                follow(follower, gOTOGARDEN()),
                follow(follower, iNTAKEGARDEN()),
                stopIntakeAndTransfer(),

                follow(follower, gOTOTOPANGLESHOOT1()),
                shootBalls(),
                nextShotAt(ShotSpot.TOP_SHOOT_2),

                follow(follower, gOTOTOPFLOWER()),
                flowerDown(),
                runIntakeAndTransfer(),
                follow(follower, iNTAKETOPFLOWER()),
                stopIntakeAndTransfer(),

                // The path runs; the flower ramp goes up after a delay while it drives.
                parallel(
                        follow(follower, gOTOTOPANGLESHOOT2()),
                        sequential(waitMs(RobotConstants.ThreeTipPoints.FLOWER_UP_DELAY_MS), flowerUp())
                ),
                shootBalls(),
                nextShotAt(ShotSpot.BOTTOM_SHOOT_1),

                follow(follower, gOTOLEFTFLOWER()),
                flowerDown(),
                runIntakeAndTransfer(),
                follow(follower, iNTAKELEFTFLOWER()),
                stopIntakeAndTransfer(),

                parallel(
                        follow(follower, gOTOBOTTOMANGLESHOOT1()),
                        sequential(waitMs(RobotConstants.ThreeTipPoints.FLOWER_UP_DELAY_MS), flowerUp())
                ),
                shootBalls(),
                nextShotAt(ShotSpot.BOTTOM_SHOOT_2),

                follow(follower, gOTOALLIANCEPICKUPZONE()),
                runIntakeAndTransfer(),
                follow(follower, iNATKEALLIANCEPOLLEN()),
                stopIntakeAndTransfer(),

                follow(follower, gOTOBOTTOMANGLESHOOT2()),
                shootBalls(),

                follow(follower, pARK())
        );
    }

    public Command flowerUp() {
        return instant(() -> flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP));
    }

    public Command flowerDown() {
        return instant(() -> flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_DOWN));
    }

    public Command runIntakeAndTransfer() {
        return instant(() -> {
            intake.intake();
            intake.transfer();
        });
    }

    public Command stopIntakeAndTransfer() {
        return instant(() -> intake.stop());
    }

    /** Turns the turret on, holding the angle of the current shot (the preload shot at first). */
    public Command turretOn() {
        return instant(() -> {
            if (turret != null) {
                turret.setEnabled(true);
                applyTurretShot();
            }
        });
    }

    /** Turns the turret to the current shot's fixed angle on the robot and holds it there. */
    private void applyTurretShot() {
        if (turret != null) {
            turret.setHomeAngle(Math.toRadians(nextShot.turretDeg()));
            turret.setMode(TurretSubsystem.TurretMode.HOME);
        }
    }

    /**
     * Switches the flywheels and the turret to the RPM, P and turret angle of the given shot.
     * Put it right after the previous shot so they are ready when the robot arrives.
     */
    private Command nextShotAt(ShotSpot spot) {
        return instant(() -> {
            nextShot = spot;
            applyTurretShot();
        });
    }

    /** True when the turret has reached its shot angle (or cannot get any closer by waiting). */
    private boolean turretReadyToShoot() {
        return turret == null
                || turret.getMode() == TurretSubsystem.TurretMode.DISABLED
                || turret.hasEncoderFault()
                || turret.isOnTarget();
    }

    /**
     * Waits for the flywheels (the current shot's RPM and P) and the turret (its fixed angle),
     * opens the gate, feeds the balls, then stops the intake/transfer and closes the gate.
     */
    public Command shootBalls() {
        return sequential(
                race(
                        waitUntil(() -> outtake.atSpeed()),
                        waitMs(RobotConstants.Auto.SPIN_UP_TIMEOUT_MS)
                ),
                race(
                        waitUntil(this::turretReadyToShoot),
                        waitMs(RobotConstants.Turret.AIM_WAIT_TIMEOUT_MS)
                ),
                instant(() -> {
                    // The turret stays perfectly still while the balls leave.
                    if (turret != null) {
                        turret.setShotFreeze(true);
                    }
                    outtake.setGateOpen(true);
                }),
                waitMs(RobotConstants.Auto.GATE_OPEN_WAIT_MS),
                instant(() -> {
                    intake.intake();
                    intake.transfer();
                }),
                waitMs(RobotConstants.Auto.FEED_TIME_MS),
                instant(() -> {
                    intake.stop();
                    outtake.setGateOpen(false);
                    if (turret != null) {
                        turret.setShotFreeze(false);
                    }
                })
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        intake = new IntakeSubsystem(hardwareMap);
        outtake = new OuttakeSubsystem(hardwareMap);
        flowerServo = hardwareMap.get(Servo.class, RobotConstants.FlowerRamp.NAME);
        flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP);
        follower = Constants.create(hardwareMap);
        // Builds the points from Panels and gives the follower the start pose (and records it
        // as the TeleOp hand-off pose in case auto is stopped before it ever moves).
        syncStartPose();

        // Limelight, for the start pose check on this init screen only. It is not used after Play.
        LimelightSubsystem limelight = new LimelightSubsystem(hardwareMap);

        // Built after the follower: its encoder is read through a drive motor port.
        turret = new TurretSubsystem(hardwareMap);
        turret.setMode(TurretSubsystem.TurretMode.HOME);
        turret.setEnabled(false);

        // Point the turret straight forward before Play; its zero is taken at Play.
        while (opModeInInit()) {
            turret.resetAngle();
            if (isStopRequested()) {
                break;
            }
            blackboard.put(RobotBlackboard.LAST_AUTO_TURRET_ZERO_TICKS, turret.getZeroOffsetTicks());
            // Pick up path points edited in Panels (a changed start pose moves the follower).
            syncStartPose();
            flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP);
            telemetry.addLine("3_tip_Auto ready - turret must point straight forward");
            // Start pose check: OK / WARNING / NO TAG from the hive AprilTags. It only reports:
            // the pose is not changed and Play is not held up.
            limelight.addStartCheck(telemetry, start);
            telemetry.update();
            sleep(20);
        }
        // The camera was only for the init screen: stop asking it for frames.
        limelight.stop();
        if (isStopRequested()) {
            return;
        }

        // Final read of the Panels values: every path below is built from them right now.
        syncStartPose();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            if (!isStopRequested()) {
                blackboard.put(RobotBlackboard.LAST_AUTO_POSE, follower.pose());
                turret.update(follower.pose());
                // Flywheels run at the current shot's fixed RPM and P (no table, no calculator).
                outtake.outtakeAt(nextShot.rpm(), nextShot.p());
            }
            Scheduler.execute();
            intake.update();
            outtake.update();

            turret.addTelemetry(telemetry);
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("Outtake RPM (L/R)", "%.0f / %.0f (atSpeed=%b)",
                    outtake.getLeftRpm(), outtake.getRightRpm(), outtake.atSpeed());
            telemetry.addData("Shot", "%s: %.0f RPM, P %.4f, turret %.1f deg",
                    nextShot, nextShot.rpm(), nextShot.p(), nextShot.turretDeg());
            telemetry.addData("Outtake Gate", outtake.isGateOpen() ? "OPEN" : "CLOSED");

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        follower.stop();
        outtake.stop();
        flowerServo.setPosition(RobotConstants.FlowerRamp.FLOWER_UP);
        turret.stop();
    }

    public Path gOTOGARDEN() {
        return Paths.curve(start, gOTOGARDENControl1, gOTOGARDEN).linear(start, gOTOGARDEN);
    }

    public Path iNTAKEGARDEN() {
        return Paths.line(gOTOGARDEN, iNTAKEGARDEN).tangent();
    }

    public Path gOTOTOPANGLESHOOT1() {
        return Paths.line(iNTAKEGARDEN, gOTOTOPANGLESHOOT1).heading(Interpolator.piecewise().until(RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_1_SPLIT_1, Interpolator.linear(gOTOTOPANGLESHOOT1Segment1Start, gOTOTOPANGLESHOOT1Segment1End)).until(RobotConstants.ThreeTipPoints.GO_TO_TOP_ANGLE_SHOOT_1_SPLIT_2, Interpolator.tangent.reverse()).until(1, Interpolator.linear(gOTOTOPANGLESHOOT1Segment3Start, gOTOTOPANGLESHOOT1Segment3End)));
    }

    public Path gOTOTOPFLOWER() {
        return Paths.line(gOTOTOPFLOWERStart, gOTOTOPFLOWER).linear(gOTOTOPFLOWERStart, gOTOTOPFLOWER);
    }

    public Path iNTAKETOPFLOWER() {
        return Paths.line(gOTOTOPFLOWER, iNTAKETOPFLOWER).linear(gOTOTOPFLOWER, iNTAKETOPFLOWER);
    }

    public Path gOTOTOPANGLESHOOT2() {
        return Paths.curve(gOTOTOPANGLESHOOT2Start, gOTOTOPANGLESHOOT2Control1, gOTOTOPANGLESHOOT2).linear(gOTOTOPANGLESHOOT2Start, gOTOTOPANGLESHOOT2);
    }

    public Path gOTOLEFTFLOWER() {
        return Paths.line(gOTOTOPANGLESHOOT2, gOTOLEFTFLOWER).heading(Interpolator.piecewise().until(RobotConstants.ThreeTipPoints.GO_TO_LEFT_FLOWER_SPLIT_1, Interpolator.tangent).until(1, Interpolator.linear(gOTOLEFTFLOWERSegment2Start, gOTOLEFTFLOWERSegment2End)));
    }

    public Path iNTAKELEFTFLOWER() {
        return Paths.line(gOTOLEFTFLOWER, iNTAKELEFTFLOWER).tangent();
    }

    public Path gOTOBOTTOMANGLESHOOT1() {
        return Paths.line(iNTAKELEFTFLOWER, gOTOBOTTOMANGLESHOOT1).heading(Interpolator.piecewise().until(RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_1_SPLIT_1, Interpolator.linear(gOTOBOTTOMANGLESHOOT1Segment1Start, gOTOBOTTOMANGLESHOOT1Segment1End)).until(1, Interpolator.linear(gOTOBOTTOMANGLESHOOT1Segment2Start, gOTOBOTTOMANGLESHOOT1Segment2End)));
    }

    public Path gOTOALLIANCEPICKUPZONE() {
        return Paths.line(gOTOBOTTOMANGLESHOOT1, gOTOALLIANCEPICKUPZONE).heading(Interpolator.piecewise().until(RobotConstants.ThreeTipPoints.GO_TO_ALLIANCE_PICK_UP_ZONE_SPLIT_1, Interpolator.linear(gOTOALLIANCEPICKUPZONESegment1Start, gOTOALLIANCEPICKUPZONESegment1End)).until(RobotConstants.ThreeTipPoints.GO_TO_ALLIANCE_PICK_UP_ZONE_SPLIT_2, Interpolator.tangent).until(1, Interpolator.linear(gOTOALLIANCEPICKUPZONESegment3Start, gOTOALLIANCEPICKUPZONESegment3End)));
    }

    public Path iNATKEALLIANCEPOLLEN() {
        return Paths.line(gOTOALLIANCEPICKUPZONE, iNATKEALLIANCEPOLLEN).tangent();
    }

    public Path gOTOBOTTOMANGLESHOOT2() {
        return Paths.line(iNATKEALLIANCEPOLLEN, gOTOBOTTOMANGLESHOOT2).heading(Interpolator.piecewise().until(RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_2_SPLIT_1, Interpolator.linear(gOTOBOTTOMANGLESHOOT2Segment1Start, gOTOBOTTOMANGLESHOOT2Segment1End)).until(RobotConstants.ThreeTipPoints.GO_TO_BOTTOM_ANGLE_SHOOT_2_SPLIT_2, Interpolator.tangent.reverse()).until(1, Interpolator.linear(gOTOBOTTOMANGLESHOOT2Segment3Start, gOTOBOTTOMANGLESHOOT2Segment3End)));
    }

    public Path pARK() {
        return Paths.line(gOTOBOTTOMANGLESHOOT2, pARK).tangent();
    }
}
