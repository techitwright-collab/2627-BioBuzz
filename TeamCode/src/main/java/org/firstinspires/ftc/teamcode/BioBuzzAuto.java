package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * BioBuzz autonomous that works from ANY legal starting spot.
 *
 * BIOBUZZ AUTO points (Competition Manual 10.5.5): LEAVE 3, PARK 5, HIVE TIP 20.
 * Robots start touching the perimeter wall with 4 pre-loaded POLLEN.
 *
 * What it does:
 *   1. Spins up the flywheel right away.
 *   2. LEAVE: drives off the wall toward the camera/shooter side.
 *   3. SCAN: if it can't see our alliance's HIVE CELL, turns slowly until it does.
 *   4. AIM: uses the same auto-aim as TeleOp to face the cell at shooting distance.
 *   5. SHOOT: once the flywheel is up to speed, runs the intake + feeder to launch all 4 POLLEN.
 *   6. Stops everything.
 *
 * How to set up: start the robot against the wall with the camera/shooter side
 * facing toward the HIVE in the middle of the field. Before Start, the Driver Hub
 * shows whether the camera can already see a cell.
 *
 * Every step has a time limit, so a missed step never leaves the robot stuck.
 */
public abstract class BioBuzzAuto extends LinearOpMode {

    // ---------------- Tuning values ----------------

    /** LEAVE: how long and how hard to drive off the wall. */
    public static double LEAVE_SECONDS = 0.6;
    public static double LEAVE_POWER = 0.4;

    /**
     * SCAN: turn a little, stop, and look. The camera blurs while the robot is
     * turning, so it only looks for tags while stopped.
     */
    public static double SCAN_TURN_POWER = 0.25;
    public static double SCAN_STEP_SECONDS = 0.25;   // how long each small turn lasts
    public static double SCAN_LOOK_SECONDS = 0.4;    // how long to sit still and look
    public static double SCAN_TIMEOUT_SECONDS = 10.0;

    /** AIM: give up aiming after this long and shoot from wherever we are. */
    public static double AIM_TIMEOUT_SECONDS = 4.0;

    /** SHOOT: max wait for the flywheel, then how long to feed all 4 POLLEN. */
    public static double SPINUP_TIMEOUT_SECONDS = 2.5;
    public static double FEED_SECONDS = 4.0;

    /** Which alliance this OpMode is for. */
    protected abstract BioBuzzVision.Alliance alliance();

    private BioBuzzHardware robot;
    private BioBuzzVision vision;
    private final ElapsedTime stepTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        robot = new BioBuzzHardware(hardwareMap);
        vision = new BioBuzzVision(hardwareMap);
        vision.alliance = alliance();

        // Show what the camera sees while waiting for Start.
        while (opModeInInit()) {
            boolean seen = vision.update();
            telemetry.addData("BioBuzz Auto", "%s alliance", alliance());
            telemetry.addData("Hive cell", seen
                    ? String.format("%s  %.1f in  bearing %.1f deg", vision.target.metadata.name,
                        vision.targetFlatDistance(), vision.target.ftcPose.bearing)
                    : "not visible yet (robot will scan for it)");
            telemetry.addLine("Point the camera/shooter side toward the HIVE.");
            telemetry.update();
            sleep(50);
        }

        robot.resetHeading();
        robot.startFlywheel();

        // 1. LEAVE: drive toward the camera/shooter side, off the wall.
        status("Leaving the wall");
        double leaveDirection = BioBuzzVision.CAMERA_FACES_BACKWARD ? -1 : 1;
        stepTimer.reset();
        while (opModeIsActive() && stepTimer.seconds() < LEAVE_SECONDS) {
            robot.driveRobotRelative(leaveDirection * LEAVE_POWER, 0, 0, 1.0);
        }
        robot.stopDrive();

        // 2. SCAN: turn a little, stop, look, repeat, until we see our cell.
        stepTimer.reset();
        boolean found = lookFor(SCAN_LOOK_SECONDS);
        while (opModeIsActive() && !found && stepTimer.seconds() < SCAN_TIMEOUT_SECONDS) {
            ElapsedTime turnTimer = new ElapsedTime();
            while (opModeIsActive() && turnTimer.seconds() < SCAN_STEP_SECONDS) {
                robot.driveRobotRelative(0, 0, SCAN_TURN_POWER, 1.0);
            }
            robot.stopDrive();
            found = lookFor(SCAN_LOOK_SECONDS);
        }
        robot.stopDrive();

        // 3. AIM: same as holding the aim button in TeleOp.
        stepTimer.reset();
        while (opModeIsActive() && stepTimer.seconds() < AIM_TIMEOUT_SECONDS) {
            vision.update();
            if (vision.isLinedUp()) {
                break;
            }
            vision.driveToShootingPosition(robot);
            telemetry.addData("Step", "Aiming");
            telemetry.addData("Auto-aim", vision.aimStatus);
            telemetry.update();
        }
        robot.stopDrive();

        // 4. SHOOT: wait for the flywheel, then feed all the POLLEN.
        status("Spinning up the flywheel");
        stepTimer.reset();
        while (opModeIsActive() && !robot.isFlywheelReady()
                && stepTimer.seconds() < SPINUP_TIMEOUT_SECONDS) {
            idle();
        }

        status("Shooting");
        stepTimer.reset();
        while (opModeIsActive() && stepTimer.seconds() < FEED_SECONDS) {
            // Only push POLLEN in while the flywheel is at speed, so shots stay consistent.
            if (robot.isFlywheelReady()) {
                robot.setIntake(1);
                robot.setFeeder(1);
            } else {
                robot.setIntake(0);
                robot.setFeeder(0);
            }
            telemetry.addData("Step", "Shooting");
            telemetry.addData("Flywheel", "%.0f ticks/s", robot.getFlywheelVelocity());
            telemetry.update();
        }

        // 5. Done.
        robot.stopAll();
        vision.close();
        status("Done");
        while (opModeIsActive()) {
            idle();
        }
    }

    /** Sits still for up to {@code seconds}, watching for our cell. Returns true if seen. */
    private boolean lookFor(double seconds) {
        ElapsedTime lookTimer = new ElapsedTime();
        while (opModeIsActive() && lookTimer.seconds() < seconds) {
            if (vision.update() && !vision.usingLastView) {
                return true;
            }
            telemetry.addData("Step", "Looking for the hive cell");
            telemetry.addData("Scanning", "%.1f s", stepTimer.seconds());
            telemetry.update();
            sleep(20);
        }
        return false;
    }

    private void status(String step) {
        telemetry.addData("Step", step);
        telemetry.update();
    }
}
