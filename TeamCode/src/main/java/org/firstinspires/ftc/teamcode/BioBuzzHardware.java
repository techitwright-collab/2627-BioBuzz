package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * All of the BioBuzz robot's hardware in one place.
 *
 * TeleOp and Autonomous OpModes both create one of these, so the motor names,
 * directions and settings only live here. The names below must match the
 * robot configuration on the Driver Hub exactly (they are case sensitive).
 *
 * Robot configuration:
 *   Control Hub   Motor 0   flywheel       UltraPlanetary HD Hex
 *   Control Hub   Motor 1   intakeMotor    Core Hex
 *   Control Hub   Servo 0   crServo        Continuous Rotation Servo (feeder)
 *   Control Hub   Servo 1   intakeServo    Servo
 *   Control Hub   I2C 0     imu            Built-in IMU
 *   Control Hub   I2C 1     externalImu    REV 9-Axis IMU (not used yet)
 *   Control Hub   I2C 3     launchDistance REV 2M Distance Sensor
 *   Control Hub   USB 3.0   launchCam      Webcam (not used yet)
 *   Expansion Hub Motor 0-3 frontLeft, frontRight, backLeft, backRight
 */
public class BioBuzzHardware {

    // ---------------- Tuning values (change these on the robot) ----------------

    /** Flywheel target speed in encoder ticks per second. */
    public static double FLYWHEEL_TARGET_VELOCITY = 1150;   // tuned at competition 2026-12-12
    /** The flywheel counts as "ready" when it is at least this fast. */
    public static double FLYWHEEL_READY_VELOCITY = 1100;

    /** Power for the intake motor when pulling game pieces in. */
    public static double INTAKE_POWER = 1.0;
    /** Power for the feeder servo that pushes pieces into the flywheel. */
    public static double FEEDER_POWER = 1.0;

    /** intakeServo positions (0.0 to 1.0). Adjust to match the mechanism. */
    public static double INTAKE_SERVO_UP = 0.0;
    public static double INTAKE_SERVO_DOWN = 1.0;

    /** Which way the Control Hub logo and USB ports face on the robot. */
    public static RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    // ---------------- Devices ----------------

    public DcMotor frontLeft, frontRight, backLeft, backRight;
    public DcMotorEx flywheel;
    public DcMotor intakeMotor;
    public CRServo feeder;
    public Servo intakeServo;
    public IMU imu;
    public DistanceSensor launchDistance;

    public BioBuzzHardware(HardwareMap hardwareMap) {
        frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft   = hardwareMap.get(DcMotor.class, "backLeft");
        backRight  = hardwareMap.get(DcMotor.class, "backRight");

        flywheel       = hardwareMap.get(DcMotorEx.class, "flywheel");
        intakeMotor    = hardwareMap.get(DcMotor.class, "intakeMotor");
        feeder         = hardwareMap.get(CRServo.class, "crServo");
        intakeServo    = hardwareMap.get(Servo.class, "intakeServo");
        imu            = hardwareMap.get(IMU.class, "imu");
        launchDistance = hardwareMap.get(DistanceSensor.class, "launchDistance");

        // Left side motors face the opposite way, so reverse them.
        // If the robot drives backwards or spins when pushing forward, flip these.
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        // backLeft is FORWARD: tested on the robot, REVERSE made it spin backward.
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        // The flywheel uses its encoder so it holds a steady speed as the battery drops.
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);

        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        feeder.setDirection(DcMotorSimple.Direction.FORWARD);

        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
    }

    // ---------------- Drive ----------------

    /**
     * Mecanum drive relative to the robot.
     * @param forward positive drives forward
     * @param strafe  positive strafes right
     * @param turn    positive turns clockwise
     * @param maxPower top speed, 0.0 to 1.0
     */
    public void driveRobotRelative(double forward, double strafe, double turn, double maxPower) {
        double fl = forward + strafe + turn;
        double fr = forward - strafe - turn;
        double bl = forward - strafe + turn;
        double br = forward + strafe - turn;

        // Scale everything down if any wheel would go over full power.
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));

        frontLeft.setPower(maxPower * fl / max);
        frontRight.setPower(maxPower * fr / max);
        backLeft.setPower(maxPower * bl / max);
        backRight.setPower(maxPower * br / max);
    }

    /** Mecanum drive relative to the field, using the IMU heading. */
    public void driveFieldRelative(double forward, double strafe, double turn, double maxPower) {
        double heading = getHeadingRadians();
        // Rotate the joystick direction by the opposite of the robot's heading.
        double rotForward = forward * Math.cos(heading) - strafe * Math.sin(heading);
        double rotStrafe  = forward * Math.sin(heading) + strafe * Math.cos(heading);
        driveRobotRelative(rotForward, rotStrafe, turn, maxPower);
    }

    /**
     * Average drive encoder position. Goes up when driving forward, down when
     * driving backward; turning and strafing mostly cancel out.
     */
    public double getForwardTicks() {
        return (frontLeft.getCurrentPosition() + frontRight.getCurrentPosition()
                + backLeft.getCurrentPosition() + backRight.getCurrentPosition()) / 4.0;
    }

    /**
     * Average drive encoder movement sideways. Goes up when strafing right
     * (front-left and back-right forward, the other two backward).
     */
    public double getStrafeTicks() {
        return (frontLeft.getCurrentPosition() - frontRight.getCurrentPosition()
                - backLeft.getCurrentPosition() + backRight.getCurrentPosition()) / 4.0;
    }

    /**
     * Encoder ticks per inch, measured with the "BioBuzz Calibrate Distance" OpMode
     * and saved on the robot. 0 = not calibrated yet (autos fall back to timed moves).
     */
    public static double TICKS_PER_INCH_FORWARD = 0;
    public static double TICKS_PER_INCH_STRAFE = 0;

    public void stopDrive() {
        driveRobotRelative(0, 0, 0, 0);
    }

    /** Robot heading in radians, counter-clockwise positive. */
    public double getHeadingRadians() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    public double getHeadingDegrees() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    /** Makes the direction the robot is facing right now "forward" for field-relative drive. */
    public void resetHeading() {
        imu.resetYaw();
    }

    // ---------------- Launcher ----------------

    /**
     * The speed the flywheel is aiming for right now. Normally
     * FLYWHEEL_TARGET_VELOCITY; the shot map changes it by distance.
     */
    private double flywheelTarget = -1;

    public double getFlywheelTarget() {
        return flywheelTarget > 0 ? flywheelTarget : FLYWHEEL_TARGET_VELOCITY;
    }

    /** Sets the target speed (takes effect next time startFlywheel() is called). */
    public void setFlywheelTarget(double ticksPerSecond) {
        flywheelTarget = ticksPerSecond;
    }

    public void startFlywheel() {
        flywheel.setVelocity(getFlywheelTarget());
    }

    public void stopFlywheel() {
        flywheel.setVelocity(0);
    }

    public double getFlywheelVelocity() {
        return flywheel.getVelocity();
    }

    public boolean isFlywheelReady() {
        // Same margin below the target as FLYWHEEL_READY_VELOCITY uses.
        double margin = FLYWHEEL_TARGET_VELOCITY - FLYWHEEL_READY_VELOCITY;
        return flywheel.getVelocity() >= getFlywheelTarget() - margin;
    }

    /** +1 feeds toward the flywheel, -1 backs out, 0 stops. */
    public void setFeeder(double direction) {
        feeder.setPower(FEEDER_POWER * direction);
    }

    /** Distance from the launch distance sensor in inches. */
    public double getLaunchDistanceInches() {
        return launchDistance.getDistance(DistanceUnit.INCH);
    }

    // ---------------- Intake ----------------

    /** +1 pulls in, -1 pushes out, 0 stops. */
    public void setIntake(double direction) {
        intakeMotor.setPower(INTAKE_POWER * direction);
    }

    public void setIntakeServoUp() {
        intakeServo.setPosition(INTAKE_SERVO_UP);
    }

    public void setIntakeServoDown() {
        intakeServo.setPosition(INTAKE_SERVO_DOWN);
    }

    /** Stops every motor and servo. */
    public void stopAll() {
        stopDrive();
        stopFlywheel();
        setFeeder(0);
        setIntake(0);
    }
}
