package org.firstinspires.ftc.teamcode.misc;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.teamcode.MainTeleOp;
import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * Turns ONE real controller into the two gamepads {@link MainTeleOp} reads, so one person
 * can drive and run the mechanisms. This is the button layout of {@link SoloTeleOp}.
 *
 * <p>FTC has no third gamepad: the SDK only gives an OpMode {@code gamepad1} and
 * {@code gamepad2}. So instead of a third controller, this class fills in two made-up
 * {@link Gamepad} objects from the one real controller every loop: {@link #driver} stands
 * in for Gamepad 1 and {@link #operator} for Gamepad 2. The robot code cannot tell the
 * difference.
 *
 * <p>Buttons use their PS5 names; the Xbox letter is in brackets.
 *
 * <p>Normal jobs (just press the button):
 * <ul>
 *   <li>Left stick = drive, right stick = turn, Share = relocalize from the Limelight
 *       (reset pose on a robot without one)</li>
 *   <li>Dpad Up / Down = speed + / -</li>
 *   <li>Dpad Left / Right = drive to the top / bottom angle shot</li>
 *   <li>Triangle (Y) = drive to the top spot, Circle (B) = drive to the bottom shooting spot</li>
 *   <li>Cross (A) hold = intake, L1 hold = outtake (the intake backwards)</li>
 *   <li>Square (X) hold, or L2 hold = transfer</li>
 *   <li>R2 hold = shoot balls</li>
 *   <li>R1 = drive to the nearest flower, then lower the ramp</li>
 * </ul>
 *
 * <p>Other jobs (hold the touchpad down, then press the button). These are the Main TeleOp
 * jobs that have no button of their own in the list above. Each one is on the button it
 * has in Main TeleOp:
 * <ul>
 *   <li>Triangle = align the chassis to the hive on/off, Cross = flower up/down</li>
 *   <li>L1 = drive to the nearest shooting spot</li>
 *   <li>Circle hold = reverse transfer, L2 hold = open the gate</li>
 *   <li>Dpad Up = turret straight ahead, Dpad Down = turret tracks the hive,
 *       Dpad Left / Right hold = move the turret by hand</li>
 * </ul>
 *
 * <p>To move a job to another button, change the line for it in {@link #update(Gamepad)}.
 * Only the buttons {@link MainTeleOp} reads today are filled in. If MainTeleOp starts
 * reading a new button, add it there too or it will do nothing in {@link SoloTeleOp}.
 */
public class SoloGamepad {

    /** Stands in for Gamepad 1: drive, speed, drive to a spot, align, flower servo. */
    public final Gamepad driver = new Gamepad();

    /** Stands in for Gamepad 2: intake, transfer, gate, shoot, turret. */
    public final Gamepad operator = new Gamepad();

    private final TwoJobButton triangle = new TwoJobButton();
    private final TwoJobButton cross = new TwoJobButton();
    private final TwoJobButton circle = new TwoJobButton();
    private final TwoJobButton leftBumper = new TwoJobButton();
    private final TwoJobButton leftTrigger = new TwoJobButton();
    private final TwoJobButton rightTrigger = new TwoJobButton();
    private final TwoJobButton dpadUp = new TwoJobButton();
    private final TwoJobButton dpadDown = new TwoJobButton();
    private final TwoJobButton dpadLeft = new TwoJobButton();
    private final TwoJobButton dpadRight = new TwoJobButton();

    /**
     * True while the button that switches the buttons to their other jobs is held. This
     * is the ONE line to change to use a different button.
     *
     * <p>Only PlayStation controllers have a touchpad button. The buttons nothing else
     * uses are {@code left_stick_button} (L3), {@code right_stick_button} (R3) and
     * {@code ps}. Do not use {@code options}: Options + Circle makes the Driver Station
     * turn the controller into gamepad 2.
     *
     * @param pad the real controller
     */
    public static boolean shiftHeld(Gamepad pad) {
        return pad.touchpad;
    }

    /**
     * Copies this loop's sticks and buttons from the real controller into {@link #driver}
     * and {@link #operator}. Call once per loop, before the robot code reads them.
     *
     * <p>The left side of every line is the Main TeleOp button the job is read from. The
     * right side is the real button that now does it.
     *
     * @param pad the real controller, normally {@code gamepad1}
     */
    public void update(Gamepad pad) {
        boolean shift = shiftHeld(pad);
        // A trigger counts as held from the same point as in MainTeleOp.
        boolean leftTriggerHeld = pad.left_trigger > RobotConstants.Intake.TRIGGER_DEADZONE;
        boolean rightTriggerHeld = pad.right_trigger > RobotConstants.Intake.TRIGGER_DEADZONE;

        // ---- One job each: the touchpad changes nothing here ----
        driver.left_stick_x = pad.left_stick_x;       // left stick: drive
        driver.left_stick_y = pad.left_stick_y;
        driver.right_stick_x = pad.right_stick_x;     // right stick: turn
        driver.share = pad.share;                     // Share: relocalize (Limelight) / reset pose
        driver.right_bumper = pad.right_bumper;       // R1: drive to the nearest flower, then lower the ramp

        // ---- Two jobs each: normal() is the plain press, shifted() is with the touchpad ----
        leftBumper.update(pad.left_bumper, shift);
        operator.triangle = leftBumper.normal();      // L1: outtake (the intake backwards)
        driver.left_bumper = leftBumper.shifted();    // + touchpad: drive to the nearest shooting spot

        triangle.update(pad.triangle, shift);
        driver.square = triangle.normal();            // Triangle (Y): drive to the top spot
        driver.triangle = triangle.shifted();         // + touchpad: align chassis to the hive

        // Options + Cross and Options + Circle are how the Driver Station makes a controller
        // gamepad 1 or gamepad 2. Those presses must not run anything, above all not the
        // drive on Circle, so a Cross or Circle press that starts with Options held is ignored.
        boolean pairing = pad.options;

        circle.update(pad.circle, shift, pairing);
        driver.circle = circle.normal();              // Circle (B): drive to the bottom shooting spot
        operator.circle = circle.shifted();           // + touchpad: reverse transfer

        cross.update(pad.cross, shift, pairing);
        operator.cross = cross.normal();              // Cross (A): intake
        driver.cross = cross.shifted();               // + touchpad: flower up/down

        leftTrigger.update(leftTriggerHeld, shift);
        // Square (X) or L2: transfer. Square has no touchpad job, so it always transfers.
        operator.square = pad.square || leftTrigger.normal();
        // + touchpad, L2: open the gate
        operator.left_trigger = leftTrigger.shifted() ? pad.left_trigger : 0f;

        rightTrigger.update(rightTriggerHeld, shift);
        operator.right_bumper = rightTrigger.normal();    // R2: shoot balls

        dpadUp.update(pad.dpad_up, shift);
        driver.dpad_up = dpadUp.normal();             // Dpad Up: speed +
        operator.dpad_up = dpadUp.shifted();          // + touchpad: turret straight ahead

        dpadDown.update(pad.dpad_down, shift);
        driver.dpad_down = dpadDown.normal();         // Dpad Down: speed -
        operator.dpad_down = dpadDown.shifted();      // + touchpad: turret tracks the hive

        dpadLeft.update(pad.dpad_left, shift);
        driver.dpad_left = dpadLeft.normal();         // Dpad Left: drive to the top angle shot
        operator.dpad_left = dpadLeft.shifted();      // + touchpad: move turret left

        dpadRight.update(pad.dpad_right, shift);
        driver.dpad_right = dpadRight.normal();       // Dpad Right: drive to the bottom angle shot
        operator.dpad_right = dpadRight.shifted();    // + touchpad: move turret right
    }

    /**
     * One real button that has a normal job and a job with the touchpad held.
     *
     * <p>The job is picked at the moment the button goes down and kept until it is let
     * go. Without that, pressing the touchpad while holding Cross for intake would stop
     * the intake and flip the flower servo in the middle of the hold.
     */
    private static final class TwoJobButton {

        private boolean pressed;
        private boolean startedShifted;
        private boolean ignored;

        /**
         * @param nowPressed whether the real button is down this loop
         * @param shiftHeld  whether the touchpad is down this loop
         */
        void update(boolean nowPressed, boolean shiftHeld) {
            update(nowPressed, shiftHeld, false);
        }

        /**
         * @param nowPressed     whether the real button is down this loop
         * @param shiftHeld      whether the touchpad is down this loop
         * @param ignoreNewPress true to make a press that starts this loop do neither job
         *                       for as long as the button stays down
         */
        void update(boolean nowPressed, boolean shiftHeld, boolean ignoreNewPress) {
            if (nowPressed && !pressed) {
                startedShifted = shiftHeld;
                ignored = ignoreNewPress;
            }
            pressed = nowPressed;
        }

        /** True while the button is held and the press started WITHOUT the touchpad. */
        boolean normal() {
            return pressed && !ignored && !startedShifted;
        }

        /** True while the button is held and the press started WITH the touchpad. */
        boolean shifted() {
            return pressed && !ignored && startedShifted;
        }
    }
}
