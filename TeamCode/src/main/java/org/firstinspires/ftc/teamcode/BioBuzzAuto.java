package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * BioBuzz autonomous that works from ANY legal starting spot.
 *
 * BIOBUZZ AUTO points (Competition Manual 10.5.5): LEAVE 3, PARK 5, HIVE TIP 20.
 * Robots start touching the perimeter wall with 4 pre-loaded POLLEN.
 *
 * What it does:
 *   1. Spins up the flywheel right away.
 *   2. LEAVE: drives off the wall toward the camera/shooter side.
 *   3. SCAN: if it can't see our alliance's HIVE CELL, turns 45 degrees left, then
 *      sweeps right in small steps (stopping to look at each one) to 45 degrees right.
 *      If it still sees nothing, it turns back to straight ahead and does NOT shoot
 *      (keeps the POLLEN for TeleOp). Set SHOOT_IF_NOT_FOUND = true to shoot anyway.
 *   4. AIM: uses the same auto-aim as TeleOp to face the cell at shooting distance.
 *   5. SHOOT: once the flywheel is up to speed, runs the intake + feeder to launch all 4 POLLEN.
 *   6. PARK: turns back square to the wall, drives back to where it started, then
 *      strafes sideways into the LOADING ZONE. Starts by PARK_BY_SECONDS no matter what,
 *      so it always has time to park.
 *   7. Stops everything.
 *
 * Standard start spots: against your alliance wall (the wall the drive team stands
 * behind), shooter facing the HIVE, right NEXT TO the LOADING ZONE but not in it.
 * Spot L = loading zone on the drive team's LEFT, Spot R = on their RIGHT.
 * Pick the spot during Init with dpad left / dpad right on gamepad 1.
 *
 * "Auto PLUS PARK" OpModes (plusPark() = true) use Spot C instead: Red on tile C1
 * (audience wall), Blue on tile D6 (back wall), shooter facing the hive cell that
 * starts UP. PARK path: Red C1 -> C2 -> B2 -> B5 -> A5, Blue D6 -> D5 -> E5 -> E2 -> F2
 * (distance sensor finds row 5 / row 2).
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
    public static double LEAVE_INCHES = 6.0;   // used once the drive is calibrated
    public static double LEAVE_POWER = 0.4;

    /**
     * SCAN: sweep from SWEEP_LEFT_DEG to SWEEP_RIGHT_DEG (gyro heading, measured
     * from where the robot faced at Start) in SWEEP_STEP_DEG steps. The camera
     * blurs while turning, so it stops and looks at each step.
     */
    public static double SWEEP_LEFT_DEG = 45;
    public static double SWEEP_RIGHT_DEG = -45;
    public static double SWEEP_STEP_DEG = 10;
    public static double SCAN_LOOK_SECONDS = 0.4;    // how long to sit still and look
    public static double SCAN_TIMEOUT_SECONDS = 8.0;

    /** Gyro turning: power per degree of error, limits, and when it's close enough. */
    public static double TURN_P = 0.02;
    public static double TURN_MAX_POWER = 0.4;
    public static double TURN_MIN_POWER = 0.12;
    public static double TURN_TOLERANCE_DEG = 2.0;
    public static double TURN_TIMEOUT_SECONDS = 1.5;

    /** If the scan never finds our HIVE CELL: false = skip shooting and go park. */
    public static boolean SHOOT_IF_NOT_FOUND = false;

    /** AIM: give up aiming after this long and shoot from wherever we are. */
    public static double AIM_TIMEOUT_SECONDS = 4.0;

    /** SHOOT: max wait for the flywheel, then how long to feed all 4 POLLEN. */
    public static double SPINUP_TIMEOUT_SECONDS = 2.5;
    public static double FEED_SECONDS = 6.0;
    /**
     * Once shooting starts, keep feeding unless the flywheel drops more than this
     * far below its target (each shot slows it down; waiting for full "ready"
     * after every shot was only letting one POLLEN out).
     */
    public static double FEED_DROP_ALLOWED = 200;

    /** PARK: start parking at this match time (seconds) even if shooting isn't finished. */
    public static double PARK_BY_SECONDS = 24.0;
    /** PARK: drive back toward the wall. */
    public static double RETURN_POWER = 0.4;
    public static double RETURN_TIMEOUT_SECONDS = 2.5;
    /**
     * PARK: after reaching the start line, back off the wall this long. LEAVE is
     * judged at the END of auto, so the robot must not be touching the wall then.
     * The LOADING ZONE is 11 in deep, so a few inches off the wall still counts.
     */
    public static double WALL_GAP_SECONDS = 0.3;
    public static double WALL_GAP_INCHES = 3.0;
    /** PARK: sideways slide along the wall into the LOADING ZONE. Tune the time at home. */
    public static double PARK_STRAFE_POWER = 0.5;
    public static double PARK_STRAFE_SECONDS = 1.2;
    public static double PARK_STRAFE_INCHES = 24.0;   // about one tile

    /**
     * Spot C (Red C1 / Blue D6) PARK. Starts earlier because it's a long trip.
     * Red path: C1 -> out -> over to the A/B line -> up to row 5 -> A5.
     * Blue (same moves): D6 -> out -> over to the E/F line -> down to row 2 -> F2.
     *   1. OUT: drive toward the hive half a tile (clears the wall and GARDEN
     *      without getting near the hive frame, which the robot bumped at 24 in).
     *   2. SLIDE: strafe 1.5 tiles toward your alliance wall (to the B/A line for
     *      red, E/F line for blue) so the drive up passes outside the hive legs.
     *   3. UP: drive along that line until the distance sensor (shooter side) reads
     *      PARK_C_WALL_INCHES from the far wall. 27 in puts the robot center ~36 in
     *      from the far wall = row 5 (red) / row 2 (blue).
     *   4. IN: strafe the rest of the way into the LOADING ZONE (B5 -> A5). Stop
     *      ~3 in short of the wall: touching ANY wall at the end of auto loses LEAVE.
     */
    public static double PARK_C_BY_SECONDS = 19.0;
    public static double PARK_C_OUT_POWER = 0.4;
    public static double PARK_C_BACK_SECONDS = 0.5;      // back-away time if not calibrated
    public static double PARK_C_BACK_MAX_SECONDS = 2.0;  // safety cap when calibrated
    public static double PARK_C_SLIDE_POWER = 0.5;
    public static double PARK_C_SLIDE_SECONDS = 1.8;
    public static double PARK_C_IN_SECONDS = 0.55;
    /**
     * Used instead of the times above once the drive is calibrated with the
     * "BioBuzz Calibrate Distance" OpMode (exact inches, not affected by battery).
     */
    public static double PARK_C_OUT_INCHES = 12.0;    // half a tile: stays clear of the hive frame
    public static double PARK_C_SLIDE_INCHES = 36.0;  // 1.5 tiles: far enough to pass outside the hive legs
    public static double PARK_C_IN_INCHES = 10.0;

    /**
     * Safety limit for any encoder move: if the robot gets blocked it gives up
     * after this long instead of pushing forever.
     */
    public static double MOVE_TIMEOUT_SECONDS = 3.0;
    public static double PARK_C_UP_POWER = 0.5;
    public static double PARK_C_UP_TIMEOUT_SECONDS = 4.0;
    public static double PARK_C_WALL_INCHES = 27.0;
    /**
     * Safety cap for the UP step (row 2 -> row 5 is ~72 in). If the distance sensor
     * never sees the far wall (blocked, mounted too high, or wrong start spot), the
     * encoders stop the robot here instead of driving into the hive.
     */
    public static double PARK_C_UP_MAX_INCHES = 76.0;

    /** Which side of the robot the LOADING ZONE is on, chosen during Init. */
    private enum ParkSide { NONE, LEFT, RIGHT, CENTER }
    private ParkSide parkSide = ParkSide.NONE;
    private final ElapsedTime matchTimer = new ElapsedTime();

    /** Which alliance this OpMode is for. */
    protected abstract BioBuzzVision.Alliance alliance();

    /** True for the "Auto PLUS PARK" OpModes: start at Red C1 / Blue D6 and park from there. */
    protected boolean plusPark() {
        return false;
    }

    private BioBuzzHardware robot;
    private BioBuzzVision vision;
    private final ElapsedTime stepTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        robot = new BioBuzzHardware(hardwareMap);
        BioBuzzTuning.load();
        vision = new BioBuzzVision(hardwareMap);
        vision.alliance = alliance();

        if (plusPark()) {
            parkSide = ParkSide.CENTER;
        }

        // Show what the camera sees while waiting for Start.
        while (opModeInInit()) {
            if (plusPark()) {
                // Spot C is fixed for the PLUS PARK OpModes.
            } else if (gamepad1.dpad_left) {
                parkSide = ParkSide.LEFT;
            } else if (gamepad1.dpad_right) {
                parkSide = ParkSide.RIGHT;
            }
            boolean seen = vision.update();
            telemetry.addData("BioBuzz Auto", "%s alliance", alliance());
            telemetry.addData("Hive cell", seen
                    ? String.format("%s  %.1f in  bearing %.1f deg", vision.target.metadata.name,
                        vision.targetFlatDistance(), vision.target.ftcPose.bearing)
                    : "not visible yet (robot will scan for it)");
            telemetry.addLine("Point the camera/shooter side toward the HIVE.");
            String spot;
            if (parkSide == ParkSide.CENTER) {
                spot = "Spot C: " + (alliance() == BioBuzzVision.Alliance.RED
                        ? "tile C1 (audience wall)" : "tile D6 (back wall)");
            } else if (parkSide == ParkSide.NONE) {
                spot = "NOT SET - robot will NOT park";
            } else {
                spot = "Spot " + (parkSide == ParkSide.LEFT ? "L" : "R")
                        + " (loading zone on drive team's " + parkSide + ")";
            }
            telemetry.addData("Start spot", plusPark() ? spot : spot + "   (dpad left = L, right = R)");
            telemetry.update();
            sleep(50);
        }

        matchTimer.reset();
        robot.resetHeading();
        double startTicks = robot.getForwardTicks();
        robot.startFlywheel();

        // 1. LEAVE: drive toward the camera/shooter side, off the wall.
        status("Leaving the wall");
        double leaveDirection = BioBuzzVision.CAMERA_FACES_BACKWARD ? -1 : 1;
        driveDistance(leaveDirection * LEAVE_POWER, 0, LEAVE_INCHES, LEAVE_SECONDS);

        // 2. SCAN: look straight ahead first, then 45 left, then step right to 45 right.
        stepTimer.reset();
        boolean found = lookFor(SCAN_LOOK_SECONDS);
        double heading = SWEEP_LEFT_DEG;
        while (opModeIsActive() && !found && heading >= SWEEP_RIGHT_DEG - 0.1
                && stepTimer.seconds() < SCAN_TIMEOUT_SECONDS) {
            turnToHeading(heading);
            found = lookFor(SCAN_LOOK_SECONDS);
            heading -= SWEEP_STEP_DEG;
        }
        if (!found) {
            // Never saw it: face straight ahead again.
            turnToHeading(0);
        }
        robot.stopDrive();

        boolean shoot = found || SHOOT_IF_NOT_FOUND;
        if (!shoot) {
            // Don't waste the POLLEN shooting blind. Keep them for TeleOp.
            robot.stopFlywheel();
            status("HIVE not found: skipping shooting");
            sleep(500);
        }

        // 3. AIM: same as holding the aim button in TeleOp.
        stepTimer.reset();
        while (shoot && opModeIsActive() && stepTimer.seconds() < AIM_TIMEOUT_SECONDS && !timeToPark()) {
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

        // Shot map: set the flywheel speed for how far away we actually are.
        if (shoot && BioBuzzShotMap.isOn() && vision.target != null) {
            robot.setFlywheelTarget(BioBuzzShotMap.speedFor(vision.targetFlatDistance(),
                    BioBuzzHardware.FLYWHEEL_TARGET_VELOCITY));
            robot.startFlywheel();
        }

        // 4. SHOOT: wait for the flywheel, then feed all the POLLEN.
        if (shoot) status("Spinning up the flywheel");
        stepTimer.reset();
        while (shoot && opModeIsActive() && !robot.isFlywheelReady()
                && stepTimer.seconds() < SPINUP_TIMEOUT_SECONDS && !timeToPark()) {
            idle();
        }

        if (shoot) status("Shooting");
        stepTimer.reset();
        while (shoot && opModeIsActive() && stepTimer.seconds() < FEED_SECONDS && !timeToPark()) {
            // Keep the intake staging POLLEN the whole time. Feed while the flywheel is
            // close enough to speed; pause only if a shot pulled it down a lot.
            robot.setIntake(1);
            boolean fastEnough = robot.getFlywheelVelocity()
                    >= robot.getFlywheelTarget() - FEED_DROP_ALLOWED;
            robot.setFeeder(fastEnough ? 1 : 0);
            telemetry.addData("Step", "Shooting");
            telemetry.addData("Flywheel", "%.0f ticks/s", robot.getFlywheelVelocity());
            telemetry.update();
        }

        robot.setIntake(0);
        robot.setFeeder(0);
        robot.stopFlywheel();

        // 5. PARK in the LOADING ZONE.
        if (parkSide == ParkSide.CENTER) {
            parkFromCenter(leaveDirection, startTicks);
        } else if (parkSide != ParkSide.NONE) {
            status("Parking: squaring up to the wall");
            turnToHeading(0);

            // Drive back toward the wall until we're back where we started.
            status("Parking: back to the wall");
            double towardWall = -leaveDirection;
            stepTimer.reset();
            while (opModeIsActive() && stepTimer.seconds() < RETURN_TIMEOUT_SECONDS
                    && towardWall * (startTicks - robot.getForwardTicks()) > 0) {
                robot.driveRobotRelative(towardWall * RETURN_POWER, 0, headingHold(), 1.0);
            }
            robot.stopDrive();

            // Back off a few inches so we're not touching the wall at the end (LEAVE).
            driveDistance(leaveDirection * LEAVE_POWER, 0, WALL_GAP_INCHES, WALL_GAP_SECONDS);

            // Slide sideways into the loading zone. The drive team's left is the
            // robot's right when the robot's front faces the wall (camera faces back).
            status("Parking: sliding into the loading zone");
            double strafe = (parkSide == ParkSide.LEFT ? 1 : -1)
                    * (BioBuzzVision.CAMERA_FACES_BACKWARD ? 1 : -1);
            driveDistance(0, strafe * PARK_STRAFE_POWER, PARK_STRAFE_INCHES, PARK_STRAFE_SECONDS);
        }

        // 6. Done.
        robot.stopAll();
        vision.close();
        status("Done");
        while (opModeIsActive()) {
            idle();
        }
    }

    /**
     * Turns in place to a gyro heading (degrees, counter-clockwise positive,
     * 0 = the way the robot faced at Start), then stops.
     */
    private void turnToHeading(double targetDeg) {
        ElapsedTime turnTimer = new ElapsedTime();
        while (opModeIsActive() && turnTimer.seconds() < TURN_TIMEOUT_SECONDS) {
            double error = AngleUnit.normalizeDegrees(targetDeg - robot.getHeadingDegrees());
            if (Math.abs(error) < TURN_TOLERANCE_DEG) {
                break;
            }
            // Positive error means turn counter-clockwise, which is negative "turn" here.
            double power = Range.clip(Math.abs(error) * TURN_P, TURN_MIN_POWER, TURN_MAX_POWER);
            robot.driveRobotRelative(0, 0, -Math.signum(error) * power, 1.0);
            telemetry.addData("Step", "Turning to %.0f deg", targetDeg);
            telemetry.addData("Heading", "%.1f deg", robot.getHeadingDegrees());
            telemetry.update();
        }
        robot.stopDrive();
    }

    /** True once it's time to stop shooting and go park. */
    private boolean timeToPark() {
        double parkBy = parkSide == ParkSide.CENTER ? PARK_C_BY_SECONDS : PARK_BY_SECONDS;
        return parkSide != ParkSide.NONE && matchTimer.seconds() > parkBy;
    }

    /**
     * PARK from Spot C (Red C1 / Blue D6). The field is the same for both colors
     * turned 180 degrees, so the robot does the same moves: back off to half a tile
     * from the start wall (before turning, so it never swings into the hive),
     * one tile to the robot's right (toward the alliance wall), toward the shooter
     * side until the distance sensor sees the far wall, then right again into the
     * loading zone.
     */
    private void parkFromCenter(double towardHive, double startTicks) {
        // After aiming the robot can be close to the hive. Turning there swings a
        // corner into the hive, so first back straight away (no turning) until we
        // are only PARK_C_OUT_INCHES from the start wall, then square up.
        status("Parking (C): backing away from the hive");
        boolean calibrated = BioBuzzHardware.TICKS_PER_INCH_FORWARD > 0;
        stepTimer.reset();
        while (opModeIsActive()) {
            if (calibrated) {
                if (outInches(towardHive, startTicks) <= PARK_C_OUT_INCHES
                        || stepTimer.seconds() > PARK_C_BACK_MAX_SECONDS) {
                    break;
                }
            } else if (stepTimer.seconds() > PARK_C_BACK_SECONDS) {
                break;
            }
            robot.driveRobotRelative(-towardHive * PARK_C_OUT_POWER, 0, 0, 1.0);
            telemetry.addData("Step", "Parking (C): backing away from the hive");
            if (calibrated) {
                telemetry.addData("Out from wall", "%.0f in (target %.0f)",
                        outInches(towardHive, startTicks), PARK_C_OUT_INCHES);
            }
            telemetry.update();
        }
        robot.stopDrive();

        status("Parking (C): squaring up");
        turnToHeading(0);

        // Now square, fix the distance from the start wall (in or out) if we can measure it.
        if (calibrated) {
            double error = PARK_C_OUT_INCHES - outInches(towardHive, startTicks);
            if (Math.abs(error) > 2) {
                status("Parking (C): half a tile off the wall");
                driveDistance(Math.signum(error) * towardHive * PARK_C_OUT_POWER, 0,
                        Math.abs(error), 0);
            }
        }

        // Robot's right = toward our alliance wall from this start (front faces the
        // start wall when the camera faces backward).
        status("Parking (C): one tile toward the alliance wall");
        double strafe = BioBuzzVision.CAMERA_FACES_BACKWARD ? 1 : -1;
        driveDistance(0, strafe * PARK_C_SLIDE_POWER, PARK_C_SLIDE_INCHES, PARK_C_SLIDE_SECONDS);

        status("Parking (C): driving up to row 5");
        stepTimer.reset();
        double upStart = robot.getForwardTicks();
        while (opModeIsActive() && stepTimer.seconds() < PARK_C_UP_TIMEOUT_SECONDS) {
            double inches = robot.getLaunchDistanceInches();
            if (inches < PARK_C_WALL_INCHES) {
                break;
            }
            if (BioBuzzHardware.TICKS_PER_INCH_FORWARD > 0
                    && Math.abs(robot.getForwardTicks() - upStart) / BioBuzzHardware.TICKS_PER_INCH_FORWARD
                        > PARK_C_UP_MAX_INCHES) {
                break;
            }
            robot.driveRobotRelative(towardHive * PARK_C_UP_POWER, 0, headingHold(), 1.0);
            telemetry.addData("Step", "Parking (C): driving up to row 5");
            telemetry.addData("Far wall", "%.0f in (stop at %.0f)", inches, PARK_C_WALL_INCHES);
            telemetry.update();
        }
        robot.stopDrive();

        status("Parking (C): sliding into the loading zone");
        driveDistance(0, strafe * PARK_C_SLIDE_POWER, PARK_C_IN_INCHES, PARK_C_IN_SECONDS);
    }

    /** How far (inches) the robot is from where it started, toward the hive. */
    private double outInches(double towardHive, double startTicks) {
        return towardHive * (robot.getForwardTicks() - startTicks)
                / BioBuzzHardware.TICKS_PER_INCH_FORWARD;
    }

    private void driveDistance(double forward, double strafe, double inches, double fallbackSeconds) {
        driveDistance(this, robot, forward, strafe, inches, fallbackSeconds);
    }

    /**
     * Drives straight (forward OR strafe power, holding heading 0) for {@code inches}
     * using the wheel encoders. If the drive isn't calibrated yet (ticks per inch = 0),
     * it drives for {@code fallbackSeconds} instead, like before. Shared by all autos.
     */
    static void driveDistance(LinearOpMode op, BioBuzzHardware robot, double forward,
                              double strafe, double inches, double fallbackSeconds) {
        boolean isStrafe = strafe != 0;
        double ticksPerInch = isStrafe ? BioBuzzHardware.TICKS_PER_INCH_STRAFE
                : BioBuzzHardware.TICKS_PER_INCH_FORWARD;
        boolean useEncoders = ticksPerInch > 0;
        double start = isStrafe ? robot.getStrafeTicks() : robot.getForwardTicks();
        double limit = useEncoders ? MOVE_TIMEOUT_SECONDS : fallbackSeconds;
        ElapsedTime moveTimer = new ElapsedTime();
        while (op.opModeIsActive() && moveTimer.seconds() < limit) {
            if (useEncoders) {
                double now = isStrafe ? robot.getStrafeTicks() : robot.getForwardTicks();
                double moved = Math.abs(now - start) / ticksPerInch;
                if (moved >= inches) {
                    break;
                }
                op.telemetry.addData("Moved", "%.1f of %.1f in", moved, inches);
                op.telemetry.update();
            }
            double error = AngleUnit.normalizeDegrees(0 - robot.getHeadingDegrees());
            double hold = Range.clip(-error * TURN_P, -0.2, 0.2);
            robot.driveRobotRelative(forward, strafe, hold, 1.0);
        }
        robot.stopDrive();
    }

    /** Small turn correction that keeps the robot square to the wall (heading 0). */
    private double headingHold() {
        double error = AngleUnit.normalizeDegrees(0 - robot.getHeadingDegrees());
        return Range.clip(-error * TURN_P, -0.2, 0.2);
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
