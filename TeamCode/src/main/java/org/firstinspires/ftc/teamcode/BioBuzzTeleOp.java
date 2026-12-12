package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * BioBuzz driver-controlled OpMode: mecanum drive plus flywheel launcher and intake.
 *
 * Driving (gamepad 1)
 *   Left stick        up = forward, down = backward, left/right = strafe
 *   Right stick X     rotate left/right
 *   R2 (hold)         precision mode: smaller, slower movements for lining up
 *   Cross/A (hold)    auto-aim: face the HIVE CELL opening and drive to shooting distance
 *                     using the webcam and the cell's AprilTag cluster
 *   Back / Share      switch between field-relative and robot-relative drive
 *   Start / Options   reset heading (point the robot away from you first)
 *
 * Rumble alerts
 *   Gamepad 2 buzzes once when the flywheel reaches shooting speed
 *     (again after it recovers from a shot slowing it down).
 *   Gamepad 1 gives two quick buzzes when auto-aim is LINED UP.
 *
 * Field tuning (no laptop needed; values are saved on the robot)
 *   Hold gamepad 2 SHARE/BACK, then:
 *     Dpad up / down     flywheel speed +25 / -25 ticks/s
 *     Dpad right / left  shooting distance +1 / -1 inch
 *     Cross              shot map: record (camera distance, flywheel speed)
 *     Triangle           shot map: clear all points
 *   (The intake servo ignores the dpad while SHARE is held.)
 *
 * Before Start (during Init)
 *   Dpad left         aim at BLUE alliance cells
 *   Dpad right        aim at RED alliance cells
 *
 * Flywheel
 *   Gamepad 2 L2      spin the flywheel up
 *   Gamepad 2 L1      stop the flywheel
 *   Gamepad 1 Y / B   flywheel on / off (backup for a one-driver practice)
 *
 * Intake and feeder (gamepad 2)
 *   R1 (hold)         spin the intake motor
 *   R2 (hold)         spin the intake motor AND the crServo feeder together,
 *                     but only once the flywheel is on and up to speed
 *   Triangle/Y (hold) reverse the intake motor AND the crServo (clear a jam)
 *   Cross/A (hold)    reverse just the intake motor
 *
 * Other mechanisms (gamepad 1 OR gamepad 2 unless noted)
 *   Square/X (hold, gamepad 1 only) feed into the flywheel (only once the flywheel is up to speed)
 *   X (hold, gamepad 2 only) back the feeder out
 *   Right bumper      intake in (hold)
 *   Left bumper       intake out (hold, gamepad 1 only; L1 on gamepad 2 stops the flywheel)
 *   Dpad up / down    intake servo up / down
 */
@TeleOp(name = "BioBuzz TeleOp", group = "BioBuzz")
public class BioBuzzTeleOp extends OpMode {

    /** Top drive speed normally and in precision mode (R2). */
    static final double DRIVE_SPEED = 1.0;
    static final double PRECISION_SPEED = 0.3;
    /** Ignore tiny stick movements so the robot doesn't creep. */
    static final double DEADZONE = 0.05;

    BioBuzzHardware robot;
    BioBuzzVision vision;
    // Robot-relative by default: "forward" is always the robot's front, no matter where it faced at Start.
    boolean fieldRelative = false;
    boolean lastToggleButton = false;
    boolean flywheelOn = false;

    /** Rumble alerts: each fires once, then re-arms (see loop). */
    boolean lastTuneUp, lastTuneDown, lastTuneLeft, lastTuneRight, lastTuneCross, lastTuneTriangle;
    /** True after the driver changes the speed by hand, until a map point is recorded. */
    boolean manualSpeed = false;
    double lastMapSpeed = -1;
    boolean flywheelReadyAlerted = false;
    boolean linedUpAlerted = false;
    /** Flywheel must drop this far below "ready" (e.g. after a shot) before it buzzes again. */
    static final double REARM_DROP = 150;

    @Override
    public void init() {
        robot = new BioBuzzHardware(hardwareMap);
        BioBuzzTuning.load();
        vision = new BioBuzzVision(hardwareMap);
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_left || gamepad2.dpad_left) {
            vision.alliance = BioBuzzVision.Alliance.BLUE;
        } else if (gamepad1.dpad_right || gamepad2.dpad_right) {
            vision.alliance = BioBuzzVision.Alliance.RED;
        }
        telemetry.addData("Alliance", "%s   (dpad left = BLUE, dpad right = RED)", vision.alliance);
        telemetry.addLine("Face the robot away from the driver before pressing Start.");
        telemetry.update();
    }

    @Override
    public void start() {
        robot.resetHeading();
    }

    @Override
    public void loop() {
        // ---------------- Drive ----------------
        double forward = deadzone(-gamepad1.left_stick_y);
        double strafe  = deadzone(gamepad1.left_stick_x);
        double turn    = deadzone(gamepad1.right_stick_x);
        boolean precision = gamepad1.right_trigger > 0.5;
        double speed   = precision ? PRECISION_SPEED : DRIVE_SPEED;

        boolean toggleButton = gamepad1.back;
        if (toggleButton && !lastToggleButton) {
            fieldRelative = !fieldRelative;
        }
        lastToggleButton = toggleButton;

        if (gamepad1.start) {
            robot.resetHeading();
        }

        boolean tagVisible = vision.update();
        boolean autoAim = gamepad1.a;   // cross on a PlayStation controller

        if (autoAim) {
            // Lets go of the sticks: the camera drives. Stops if no tag is visible.
            vision.driveToShootingPosition(robot);
        } else if (fieldRelative) {
            robot.driveFieldRelative(forward, strafe, turn, speed);
        } else {
            robot.driveRobotRelative(forward, strafe, turn, speed);
        }

        // ---------------- Flywheel ----------------
        if (gamepad2.left_trigger > 0.5 || gamepad1.y) {
            flywheelOn = true;
        } else if (gamepad2.left_bumper || gamepad1.b) {
            flywheelOn = false;
        }

        // Shot map: pick the flywheel speed from how far away the hive cell is.
        double flywheelTarget = BioBuzzHardware.FLYWHEEL_TARGET_VELOCITY;
        boolean mapActive = BioBuzzShotMap.isOn() && !manualSpeed;
        if (mapActive) {
            if (tagVisible) {
                lastMapSpeed = BioBuzzShotMap.speedFor(vision.targetFlatDistance(), flywheelTarget);
            }
            if (lastMapSpeed > 0) {
                flywheelTarget = lastMapSpeed;   // hold the last value if the tags drop out
            }
        }
        robot.setFlywheelTarget(flywheelTarget);

        if (flywheelOn) {
            robot.startFlywheel();
        } else {
            robot.stopFlywheel();
        }

        // ---------------- Feeder ----------------
        boolean flywheelReady = flywheelOn && robot.isFlywheelReady();

        // ---------------- Rumble alerts ----------------
        if (flywheelReady && !flywheelReadyAlerted) {
            gamepad2.rumble(300);
            flywheelReadyAlerted = true;
        } else if (!flywheelOn || robot.getFlywheelVelocity()
                < robot.getFlywheelTarget() - 50 - REARM_DROP) {
            flywheelReadyAlerted = false;
        }
        if (autoAim && vision.isLinedUp() && !linedUpAlerted) {
            gamepad1.rumbleBlips(2);
            linedUpAlerted = true;
        } else if (!autoAim) {
            linedUpAlerted = false;
        }
        boolean shootRequested = gamepad2.right_trigger > 0.5;
        boolean intakeAndFeed = shootRequested && flywheelReady;
        // While SHARE is held, triangle and cross are used for the shot map instead.
        boolean reverseAll = gamepad2.y && !gamepad2.back;
        boolean reverseIntake = gamepad2.a && !gamepad2.back;
        boolean feedRequested = gamepad1.x;   // square on a PlayStation controller
        if (reverseAll) {
            robot.setFeeder(-1);
        } else if (intakeAndFeed) {
            robot.setFeeder(1);
        } else if (feedRequested && flywheelReady) {
            robot.setFeeder(1);
        } else if (gamepad2.x) {
            robot.setFeeder(-1);
        } else {
            robot.setFeeder(0);
        }

        // ---------------- Intake ----------------
        if (reverseAll || reverseIntake) {
            robot.setIntake(-1);
        } else if (intakeAndFeed || gamepad1.right_bumper || gamepad2.right_bumper) {
            robot.setIntake(1);
        } else if (gamepad1.left_bumper) {
            robot.setIntake(-1);
        } else {
            robot.setIntake(0);
        }

        // ---------------- Field tuning (hold gamepad 2 SHARE/BACK) ----------------
        boolean tuning = gamepad2.back;
        if (tuning) {
            boolean changed = false;
            if (gamepad2.dpad_up && !lastTuneUp) {
                BioBuzzTuning.setFlywheel(robot.getFlywheelTarget() + BioBuzzTuning.FLYWHEEL_STEP);
                manualSpeed = true;
                changed = true;
            }
            if (gamepad2.dpad_down && !lastTuneDown) {
                BioBuzzTuning.setFlywheel(robot.getFlywheelTarget() - BioBuzzTuning.FLYWHEEL_STEP);
                manualSpeed = true;
                changed = true;
            }
            if (gamepad2.dpad_right && !lastTuneRight) {
                BioBuzzTuning.setDistance(BioBuzzVision.SHOOTING_DISTANCE + BioBuzzTuning.DISTANCE_STEP);
                changed = true;
            }
            if (gamepad2.dpad_left && !lastTuneLeft) {
                BioBuzzTuning.setDistance(BioBuzzVision.SHOOTING_DISTANCE - BioBuzzTuning.DISTANCE_STEP);
                changed = true;
            }
            // Shot map: CROSS records this distance + speed, TRIANGLE clears the map.
            if (gamepad2.a && !lastTuneCross && tagVisible) {
                BioBuzzShotMap.addPoint(vision.targetFlatDistance(), BioBuzzHardware.FLYWHEEL_TARGET_VELOCITY);
                manualSpeed = false;
                lastMapSpeed = -1;
                gamepad2.rumbleBlips(1);
                changed = true;
            }
            if (gamepad2.y && !lastTuneTriangle) {
                BioBuzzShotMap.clear();
                manualSpeed = false;
                lastMapSpeed = -1;
                gamepad2.rumbleBlips(3);
                changed = true;
            }
            if (changed) {
                BioBuzzTuning.save();
            }
        }
        lastTuneUp = gamepad2.dpad_up;
        lastTuneDown = gamepad2.dpad_down;
        lastTuneLeft = gamepad2.dpad_left;
        lastTuneRight = gamepad2.dpad_right;
        lastTuneCross = gamepad2.a;
        lastTuneTriangle = gamepad2.y;

        if (gamepad1.dpad_up || (gamepad2.dpad_up && !tuning)) {
            robot.setIntakeServoUp();
        } else if (gamepad1.dpad_down || (gamepad2.dpad_down && !tuning)) {
            robot.setIntakeServoDown();
        }

        // ---------------- Telemetry ----------------
        telemetry.addData("Drive mode", "%s%s",
                autoAim ? "AUTO-AIM" : (fieldRelative ? "FIELD relative" : "ROBOT relative"),
                precision && !autoAim ? " (precision)" : "");
        if (autoAim) {
            telemetry.addData("Auto-aim", vision.aimStatus);
        }
        if (tagVisible) {
            telemetry.addData("Hive cell", "%s  %.1f in  bearing %.1f deg  %s",
                    vision.target.metadata.name, vision.targetFlatDistance(),
                    vision.target.ftcPose.bearing, vision.isLinedUp() ? "LINED UP" : "");
        } else {
            telemetry.addData("Hive cell", "%s alliance: none scorable in view%s",
                    vision.alliance, autoAim ? ", robot stopped" : "");
        }
        telemetry.addData("Heading (deg)", "%.1f", robot.getHeadingDegrees());
        telemetry.addData(tuning ? ">> TUNING" : "Tuning", "flywheel %.0f ticks/s, shoot at %.0f in%s",
                BioBuzzHardware.FLYWHEEL_TARGET_VELOCITY, BioBuzzVision.SHOOTING_DISTANCE,
                tuning ? "  (dpad up/down = speed, left/right = distance)" : "  (hold G2 SHARE to tune)");
        telemetry.addData("Shot map", "%d points, %s%s", BioBuzzShotMap.size(),
                !BioBuzzShotMap.isOn() ? "OFF (needs 2+)" : (manualSpeed ? "paused (manual speed)" : "ON"),
                tuning ? "  (SHARE+CROSS = record, SHARE+TRIANGLE = clear)" : "");
        telemetry.addData("Flywheel", "%s  %.0f / %.0f ticks/s",
                flywheelOn ? (robot.isFlywheelReady() ? "READY" : "spinning up") : "off",
                robot.getFlywheelVelocity(), robot.getFlywheelTarget());
        if ((feedRequested || shootRequested) && !flywheelReady) {
            telemetry.addLine("Feeder waiting: turn on the flywheel (L2 on gamepad 2) and let it reach speed");
        }
        telemetry.addData("Launch distance (in)", "%.1f", robot.getLaunchDistanceInches());
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.stopAll();
        vision.close();
    }

    private static double deadzone(double value) {
        return Math.abs(value) < DEADZONE ? 0 : value;
    }
}
