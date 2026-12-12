package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * BACKUP autonomous: LEAVE + PARK only (3 + 5 = 8 points). No camera, no shooting.
 *
 * Use this if the camera isn't working at an event. Works for either alliance.
 *
 * Setup: same start spots as BioBuzz Auto. Against your alliance wall, shooter
 * facing the HIVE, right next to the LOADING ZONE. During Init press dpad left
 * (Spot L, loading zone on the drive team's left) or dpad right (Spot R).
 *
 * What it does: waits START_DELAY_SECONDS (to stay out of your partner's way),
 * drives a few inches off the wall, then slides sideways into the loading zone.
 */
@Autonomous(name = "BioBuzz Auto PARK ONLY (backup)", group = "BioBuzz", preselectTeleOp = "BioBuzz TeleOp")
public class BioBuzzAutoParkOnly extends LinearOpMode {

    /** Wait this long before moving, e.g. to let your partner go first. */
    public static double START_DELAY_SECONDS = 0;

    @Override
    public void runOpMode() {
        BioBuzzHardware robot = new BioBuzzHardware(hardwareMap);
        int side = 0;   // +1 = Spot L, -1 = Spot R, 0 = not set

        while (opModeInInit()) {
            if (gamepad1.dpad_left) {
                side = 1;
            } else if (gamepad1.dpad_right) {
                side = -1;
            }
            telemetry.addData("BioBuzz Auto", "PARK ONLY (backup, no camera)");
            telemetry.addData("Start spot", side == 0
                    ? "NOT SET - will only LEAVE. Dpad left = Spot L, dpad right = Spot R"
                    : (side > 0 ? "Spot L (loading zone on drive team's LEFT)"
                                : "Spot R (loading zone on drive team's RIGHT)"));
            telemetry.update();
            sleep(50);
        }

        robot.resetHeading();
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < START_DELAY_SECONDS) {
            idle();
        }

        // LEAVE: a few inches off the wall, toward the HIVE (camera/shooter side).
        double offWall = BioBuzzVision.CAMERA_FACES_BACKWARD ? -1 : 1;
        timer.reset();
        while (opModeIsActive() && timer.seconds() < BioBuzzAuto.WALL_GAP_SECONDS) {
            robot.driveRobotRelative(offWall * BioBuzzAuto.LEAVE_POWER, 0, hold(robot), 1.0);
        }
        robot.stopDrive();

        // PARK: slide sideways along the wall into the loading zone.
        if (side != 0) {
            double strafe = side * (BioBuzzVision.CAMERA_FACES_BACKWARD ? 1 : -1);
            timer.reset();
            while (opModeIsActive() && timer.seconds() < BioBuzzAuto.PARK_STRAFE_SECONDS) {
                robot.driveRobotRelative(0, strafe * BioBuzzAuto.PARK_STRAFE_POWER, hold(robot), 1.0);
            }
        }
        robot.stopAll();
        telemetry.addData("Step", "Done");
        telemetry.update();
        while (opModeIsActive()) {
            idle();
        }
    }

    /** Keeps the robot square to the wall while it drives. */
    private double hold(BioBuzzHardware robot) {
        double error = AngleUnit.normalizeDegrees(0 - robot.getHeadingDegrees());
        return Range.clip(-error * BioBuzzAuto.TURN_P, -0.2, 0.2);
    }
}
