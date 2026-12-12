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
 *     R1 / L1            aim offset: shots go 1 deg more RIGHT / LEFT
 *   (The intake servo, R1 intake and L1 flywheel stop ignore these while SHARE is held.)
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
    boolean fieldRelative = true;
    boolean lastToggleButton = false;
    boolean flywheelOn = false;

    /** Rumble alerts: each fires once, then re-arms (see loop). */
    boolean lastTuneUp, lastTuneDown, lastTuneLeft, lastTuneRight, lastTuneR1, lastTuneL1;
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
        } else if ((gamepad2.left_bumper && !gamepad2.back) || gamepad1.b) {
            flywheelOn = false;
        }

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
                < BioBuzzHardware.FLYWHEEL_READY_VELOCITY - REARM_DROP) {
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
        boolean reverseAll = gamepad2.y;
        boolean reverseIntake = gamepad2.a;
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
        } else if (intakeAndFeed || gamepad1.right_bumper || (gamepad2.right_bumper && !gamepad2.back)) {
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
                BioBuzzTuning.setFlywheel(BioBuzzHardware.FLYWHEEL_TARGET_VELOCITY + BioBuzzTuning.FLYWHEEL_STEP);
                changed = true;
            }
            if (gamepad2.dpad_down && !lastTuneDown) {
                BioBuzzTuning.setFlywheel(BioBuzzHardware.FLYWHEEL_TARGET_VELOCITY - BioBuzzTuning.FLYWHEEL_STEP);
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
            if (gamepad2.right_bumper && !lastTuneR1) {
                BioBuzzTuning.setAimOffset(BioBuzzVision.AIM_OFFSET_DEG + BioBuzzTuning.AIM_STEP);
                changed = true;
            }
            if (gamepad2.left_bumper && !lastTuneL1) {
                BioBuzzTuning.setAimOffset(BioBuzzVision.AIM_OFFSET_DEG - BioBuzzTuning.AIM_STEP);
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
        lastTuneR1 = gamepad2.right_bumper;
        lastTuneL1 = gamepad2.left_bumper;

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
        telemetry.addData(tuning ? ">> TUNING" : "Tuning", "flywheel %.0f ticks/s, shoot at %.0f in, aim %+.0f deg%s",
                BioBuzzHardware.FLYWHEEL_TARGET_VELOCITY, BioBuzzVision.SHOOTING_DISTANCE,
                BioBuzzVision.AIM_OFFSET_DEG,
                tuning ? "  (dpad up/down = speed, left/right = distance, R1/L1 = aim right/left)" : "  (hold G2 SHARE to tune)");
        telemetry.addData("Flywheel", "%s  %.0f / %.0f ticks/s",
                flywheelOn ? (robot.isFlywheelReady() ? "READY" : "spinning up") : "off",
                robot.getFlywheelVelocity(), BioBuzzHardware.FLYWHEEL_TARGET_VELOCITY);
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
