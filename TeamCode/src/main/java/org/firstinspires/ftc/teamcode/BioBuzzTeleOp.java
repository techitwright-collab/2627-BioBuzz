package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * BioBuzz driver-controlled OpMode: mecanum drive plus flywheel launcher and intake.
 *
 * Driving (gamepad 1)
 *   Left stick        drive and strafe
 *   Right stick X     turn
 *   Left trigger      slow mode (hold)
 *   Back / Share      switch between field-relative and robot-relative drive
 *   Start / Options   reset heading (point the robot away from you first)
 *
 * Mechanisms (gamepad 1 OR gamepad 2, so one or two drivers both work)
 *   Y                 flywheel on
 *   B                 flywheel off
 *   A (hold)          feed into the flywheel (only once the flywheel is up to speed)
 *   X (hold)          back the feeder out
 *   Right bumper      intake in (hold)
 *   Left bumper       intake out (hold)
 *   Dpad up / down    intake servo up / down
 */
@TeleOp(name = "BioBuzz TeleOp", group = "BioBuzz")
public class BioBuzzTeleOp extends OpMode {

    /** Top drive speed normally and in slow mode. */
    static final double DRIVE_SPEED = 1.0;
    static final double SLOW_SPEED = 0.4;
    /** Ignore tiny stick movements so the robot doesn't creep. */
    static final double DEADZONE = 0.05;

    BioBuzzHardware robot;
    boolean fieldRelative = true;
    boolean lastToggleButton = false;
    boolean flywheelOn = false;

    @Override
    public void init() {
        robot = new BioBuzzHardware(hardwareMap);
        telemetry.addLine("BioBuzz ready. Face the robot away from the driver before pressing Start.");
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
        double speed   = gamepad1.left_trigger > 0.5 ? SLOW_SPEED : DRIVE_SPEED;

        boolean toggleButton = gamepad1.back;
        if (toggleButton && !lastToggleButton) {
            fieldRelative = !fieldRelative;
        }
        lastToggleButton = toggleButton;

        if (gamepad1.start) {
            robot.resetHeading();
        }

        if (fieldRelative) {
            robot.driveFieldRelative(forward, strafe, turn, speed);
        } else {
            robot.driveRobotRelative(forward, strafe, turn, speed);
        }

        // ---------------- Flywheel ----------------
        if (gamepad1.y || gamepad2.y) {
            flywheelOn = true;
        } else if (gamepad1.b || gamepad2.b) {
            flywheelOn = false;
        }

        if (flywheelOn) {
            robot.startFlywheel();
        } else {
            robot.stopFlywheel();
        }

        // ---------------- Feeder ----------------
        boolean feedRequested = gamepad1.a || gamepad2.a;
        if (feedRequested && flywheelOn && robot.isFlywheelReady()) {
            robot.setFeeder(1);
        } else if (gamepad1.x || gamepad2.x) {
            robot.setFeeder(-1);
        } else {
            robot.setFeeder(0);
        }

        // ---------------- Intake ----------------
        if (gamepad1.right_bumper || gamepad2.right_bumper) {
            robot.setIntake(1);
        } else if (gamepad1.left_bumper || gamepad2.left_bumper) {
            robot.setIntake(-1);
        } else {
            robot.setIntake(0);
        }

        if (gamepad1.dpad_up || gamepad2.dpad_up) {
            robot.setIntakeServoUp();
        } else if (gamepad1.dpad_down || gamepad2.dpad_down) {
            robot.setIntakeServoDown();
        }

        // ---------------- Telemetry ----------------
        telemetry.addData("Drive mode", fieldRelative ? "FIELD relative" : "ROBOT relative");
        telemetry.addData("Heading (deg)", "%.1f", robot.getHeadingDegrees());
        telemetry.addData("Flywheel", "%s  %.0f / %.0f ticks/s",
                flywheelOn ? (robot.isFlywheelReady() ? "READY" : "spinning up") : "off",
                robot.getFlywheelVelocity(), BioBuzzHardware.FLYWHEEL_TARGET_VELOCITY);
        if (feedRequested && !(flywheelOn && robot.isFlywheelReady())) {
            telemetry.addLine("Feeder waiting: turn on the flywheel (Y) and let it reach speed");
        }
        telemetry.addData("Launch distance (in)", "%.1f", robot.getLaunchDistanceInches());
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.stopAll();
    }

    private static double deadzone(double value) {
        return Math.abs(value) < DEADZONE ? 0 : value;
    }
}
