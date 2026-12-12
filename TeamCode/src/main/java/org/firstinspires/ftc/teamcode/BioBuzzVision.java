package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

/**
 * Webcam AprilTag tracking for lining up a shot.
 *
 * Uses the "launchCam" webcam from the robot configuration. The robot lines up
 * square to the goal's AprilTag, pointed straight at it, at SHOOTING_DISTANCE.
 */
public class BioBuzzVision {

    // ---------------- Tuning values ----------------

    /**
     * AprilTag IDs on the goals. Leave empty to aim at ANY tag the SDK knows.
     * Fill these in with this season's goal tag IDs from the game manual,
     * for example {20, 24}, so the robot never aims at a non-goal tag.
     */
    public static int[] GOAL_TAG_IDS = {};

    /** How far from the tag (inches, camera to tag) the robot should shoot from. */
    public static double SHOOTING_DISTANCE = 40.0;

    /** How hard the robot corrects each kind of error. Raise to react faster, lower if it wobbles. */
    public static double SPEED_GAIN = 0.02;    // per inch of range error
    public static double STRAFE_GAIN = 0.015;  // per degree of tag yaw
    public static double TURN_GAIN = 0.01;     // per degree of bearing

    /** Speed limits while auto-aiming. */
    public static double MAX_AUTO_SPEED = 0.5;
    public static double MAX_AUTO_STRAFE = 0.5;
    public static double MAX_AUTO_TURN = 0.3;

    /** Close enough to call the robot "lined up". */
    public static double RANGE_TOLERANCE = 2.0;    // inches
    public static double ANGLE_TOLERANCE = 3.0;    // degrees

    // ---------------- Vision ----------------

    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;

    /** The tag being tracked this loop, or null if none is visible. */
    public AprilTagSingleDetection target = null;

    public BioBuzzVision(HardwareMap hardwareMap) {
        aprilTag = new AprilTagProcessor.Builder().build();
        // Decimation 2 is a good mix of range and frame rate. Use 3 for faster but shorter range.
        aprilTag.setDecimation(2);
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "launchCam"))
                .addProcessor(aprilTag)
                .build();
    }

    /** Looks for a goal tag. Call once per loop. Returns true if one is visible. */
    public boolean update() {
        target = null;
        List<AprilTagDetection> detections = aprilTag.getDetections();
        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagSingleDetection)) {
                continue;
            }
            AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;
            if (tag.metadata == null || !isGoalTag(tag.id)) {
                continue;
            }
            // Pick the closest goal tag if more than one is visible.
            if (target == null || tag.ftcPose.range < target.ftcPose.range) {
                target = tag;
            }
        }
        return target != null;
    }

    private static boolean isGoalTag(int id) {
        if (GOAL_TAG_IDS.length == 0) {
            return true;
        }
        for (int goalId : GOAL_TAG_IDS) {
            if (goalId == id) {
                return true;
            }
        }
        return false;
    }

    /** Range error in inches (positive means too far away). */
    public double rangeError() {
        return target.ftcPose.range - SHOOTING_DISTANCE;
    }

    public boolean isLinedUp() {
        return target != null
                && Math.abs(rangeError()) < RANGE_TOLERANCE
                && Math.abs(target.ftcPose.bearing) < ANGLE_TOLERANCE
                && Math.abs(target.ftcPose.yaw) < ANGLE_TOLERANCE;
    }

    /**
     * Drives one step toward the shooting position. Call every loop while the
     * driver holds the aim button. Does nothing if no tag is visible.
     */
    public void driveToShootingPosition(BioBuzzHardware robot) {
        if (target == null) {
            robot.stopDrive();
            return;
        }
        // Robot-relative: forward +, strafe right +, turn clockwise +.
        // A positive bearing means the tag is to the left, so turn counter-clockwise.
        // A positive yaw means the robot is off to the tag's left side, so strafe right.
        double forward = Range.clip(rangeError() * SPEED_GAIN, -MAX_AUTO_SPEED, MAX_AUTO_SPEED);
        double strafe = Range.clip(target.ftcPose.yaw * STRAFE_GAIN, -MAX_AUTO_STRAFE, MAX_AUTO_STRAFE);
        double turn = Range.clip(-target.ftcPose.bearing * TURN_GAIN, -MAX_AUTO_TURN, MAX_AUTO_TURN);
        robot.driveRobotRelative(forward, strafe, turn, 1.0);
    }

    public void close() {
        visionPortal.close();
    }
}
