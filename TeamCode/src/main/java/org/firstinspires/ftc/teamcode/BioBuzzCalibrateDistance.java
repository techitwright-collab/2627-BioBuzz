package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Measures drive encoder ticks per inch so the autos can drive exact distances.
 *
 * How to use (needs a tape measure and a clear 48 in of floor):
 *   1. Start this OpMode. Put the robot next to the tape at 0.
 *   2. Press TRIANGLE to zero the counters.
 *   3. Drive straight FORWARD or BACKWARD exactly 48 in (left stick, slow is fine;
 *      the robot holds its heading). Press CROSS to save the FORWARD value.
 *   4. Press TRIANGLE again. Strafe exactly 48 in sideways (left stick left/right).
 *      Press CIRCLE to save the STRAFE value.
 * Values are saved on the robot with the other tuning values.
 * SHARE clears both values (back to 0), so the autos go back to the old timed moves.
 */
@TeleOp(name = "BioBuzz Calibrate Distance", group = "BioBuzz")
public class BioBuzzCalibrateDistance extends LinearOpMode {

    /** The distance you drive along the tape measure, in inches. */
    public static double TEST_INCHES = 48.0;
    static final double DRIVE_SPEED = 0.35;

    @Override
    public void runOpMode() {
        BioBuzzHardware robot = new BioBuzzHardware(hardwareMap);
        BioBuzzTuning.load();

        telemetry.addLine("Press START, then TRIANGLE to zero.");
        telemetry.update();
        waitForStart();
        robot.resetHeading();

        double fwdZero = robot.getForwardTicks();
        double strafeZero = robot.getStrafeTicks();
        String message = "Press TRIANGLE to zero, then drive " + TEST_INCHES + " in.";

        while (opModeIsActive()) {
            // Simple robot-relative drive with heading hold so it goes straight.
            double forward = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = Math.max(-0.2, Math.min(0.2, robot.getHeadingDegrees() * 0.02));
            if (Math.abs(forward) < 0.05 && Math.abs(strafe) < 0.05) {
                robot.stopDrive();
            } else {
                robot.driveRobotRelative(forward, strafe, turn, DRIVE_SPEED);
            }

            double fwd = robot.getForwardTicks() - fwdZero;
            double str = robot.getStrafeTicks() - strafeZero;
            double fwdTpi = Math.abs(fwd) / TEST_INCHES;
            double strTpi = Math.abs(str) / TEST_INCHES;

            if (gamepad1.y) {
                fwdZero = robot.getForwardTicks();
                strafeZero = robot.getStrafeTicks();
                robot.resetHeading();
                message = "Zeroed. Drive exactly " + TEST_INCHES + " in.";
            } else if (gamepad1.back) {
                BioBuzzHardware.TICKS_PER_INCH_FORWARD = 0;
                BioBuzzHardware.TICKS_PER_INCH_STRAFE = 0;
                BioBuzzTuning.save();
                message = "CLEARED: autos use the old timed moves again.";
                sleep(300);
            } else if (gamepad1.a && fwdTpi > 1) {
                BioBuzzHardware.TICKS_PER_INCH_FORWARD = fwdTpi;
                BioBuzzTuning.save();
                message = String.format("SAVED forward: %.2f ticks/in", fwdTpi);
                sleep(300);
            } else if (gamepad1.b && strTpi > 1) {
                BioBuzzHardware.TICKS_PER_INCH_STRAFE = strTpi;
                BioBuzzTuning.save();
                message = String.format("SAVED strafe: %.2f ticks/in", strTpi);
                sleep(300);
            }

            telemetry.addLine(message);
            telemetry.addData("Forward ticks", "%.0f  (= %.2f ticks/in if you went %.0f in)", fwd, fwdTpi, TEST_INCHES);
            telemetry.addData("Strafe ticks", "%.0f  (= %.2f ticks/in if you went %.0f in)", str, strTpi, TEST_INCHES);
            telemetry.addData("Saved", "forward %.2f, strafe %.2f ticks/in (0 = not set)",
                    BioBuzzHardware.TICKS_PER_INCH_FORWARD, BioBuzzHardware.TICKS_PER_INCH_STRAFE);
            telemetry.addLine("TRIANGLE = zero, CROSS = save forward, CIRCLE = save strafe, SHARE = clear (timed moves)");
            telemetry.addLine("If ticks stay at 0, a drive motor encoder cable is unplugged.");
            telemetry.update();
        }
        robot.stopAll();
    }
}
