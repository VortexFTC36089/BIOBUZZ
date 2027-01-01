package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Standalone league auto: drives forward, backward and/or strafes for a set time.
 * Copy just this file into any team's TeamCode and edit the SETTINGS block below.
 *
 * Steps run in this order for every option set to true:
 * forward, backward, strafe left, strafe right.
 * No encoders, odometry or other libraries needed.
 */
@Autonomous(name = "League Universal Auto", group = "League")
public class UniversalLeagueAuto extends LinearOpMode {

    // ===================== SETTINGS: EDIT THESE =====================

    // What to do (true = do it). Several can be true; they run in the order listed.
    public static boolean FORWARD = true;
    public static boolean BACKWARD = false;
    public static boolean STRAFE_LEFT = false;   // mecanum only
    public static boolean STRAFE_RIGHT = false;  // mecanum only

    // How hard and how long each step runs.
    public static double POWER = 0.5;            // 0 to 1
    public static long DRIVE_TIME_MS = 1000;     // time for EACH step

    // Drivetrain type.
    public static boolean TANK_DRIVE = false;    // true = 2-wheel/tank, false = mecanum

    // Motor names, exactly as in the robot configuration.
    // On a tank drive FRONT_LEFT is the left motor and FRONT_RIGHT is the right motor;
    // the BACK_* names are ignored.
    public static String FRONT_LEFT = "frontLeft";
    public static String FRONT_RIGHT = "frontRight";
    public static String BACK_LEFT = "backLeft";
    public static String BACK_RIGHT = "backRight";

    // If a wheel spins the wrong way when going forward, flip its flag.
    public static boolean REVERSE_FRONT_LEFT = true;
    public static boolean REVERSE_FRONT_RIGHT = false;
    public static boolean REVERSE_BACK_LEFT = true;
    public static boolean REVERSE_BACK_RIGHT = false;

    // ================================================================

    private DcMotor fl, fr, bl, br;

    @Override
    public void runOpMode() {
        fl = initMotor(FRONT_LEFT, REVERSE_FRONT_LEFT);
        fr = initMotor(FRONT_RIGHT, REVERSE_FRONT_RIGHT);
        if (!TANK_DRIVE) {
            bl = initMotor(BACK_LEFT, REVERSE_BACK_LEFT);
            br = initMotor(BACK_RIGHT, REVERSE_BACK_RIGHT);
        }

        telemetry.addLine("League Universal Auto ready");
        telemetry.addData("Drive", TANK_DRIVE ? "tank" : "mecanum");
        telemetry.addData("Steps", "fwd=%b back=%b strafeL=%b strafeR=%b",
                FORWARD, BACKWARD, STRAFE_LEFT, STRAFE_RIGHT);
        if (TANK_DRIVE && (STRAFE_LEFT || STRAFE_RIGHT)) {
            telemetry.addLine("WARNING: tank drive cannot strafe; strafe steps will be skipped");
        }
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            return;
        }

        if (FORWARD) {
            runStep("Forward", POWER, 0);
        }
        if (BACKWARD) {
            runStep("Backward", -POWER, 0);
        }
        if (STRAFE_LEFT) {
            if (TANK_DRIVE) {
                telemetry.addLine("Skipped strafe left: tank drive cannot strafe");
                telemetry.update();
            } else {
                runStep("Strafe left", 0, -POWER);
            }
        }
        if (STRAFE_RIGHT) {
            if (TANK_DRIVE) {
                telemetry.addLine("Skipped strafe right: tank drive cannot strafe");
                telemetry.update();
            } else {
                runStep("Strafe right", 0, POWER);
            }
        }

        stopAll();
    }

    private DcMotor initMotor(String name, boolean reverse) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }

    /** Drives with the given forward and strafe (right = positive) power for DRIVE_TIME_MS. */
    private void runStep(String label, double forward, double strafe) {
        if (TANK_DRIVE) {
            fl.setPower(forward);
            fr.setPower(forward);
        } else {
            fl.setPower(forward + strafe);
            fr.setPower(forward - strafe);
            bl.setPower(forward - strafe);
            br.setPower(forward + strafe);
        }

        long end = System.currentTimeMillis() + DRIVE_TIME_MS;
        while (opModeIsActive() && System.currentTimeMillis() < end) {
            telemetry.addData("Step", label);
            telemetry.addData("Time left (ms)", end - System.currentTimeMillis());
            telemetry.update();
        }
        stopAll();
    }

    private void stopAll() {
        fl.setPower(0);
        fr.setPower(0);
        if (!TANK_DRIVE) {
            bl.setPower(0);
            br.setPower(0);
        }
    }
}
