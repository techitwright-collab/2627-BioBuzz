package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

/**
 * Webcam AprilTag tracking for lining up a shot at a BIOBUZZ HIVE CELL.
 *
 * BIOBUZZ has no single AprilTags, only four AprilTag Clusters, one under each
 * HIVE CELL: "RED SCORING", "RED AUDIENCE", "BLUE AUDIENCE" and "BLUE SCORING".
 * A cluster's pose points at the center of the cell's opening, so aiming at the
 * cluster aims at the opening. See:
 * https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tips/tech-tip-apriltag-clusters/tech-tip-apriltag-clusters.html
 *
 * Which cluster we aim at:
 *   1. Its name starts with our alliance color (RED or BLUE).
 *   2. It is right side up (|roll| < 90 degrees). Upside-down cells can't be scored.
 *   3. If more than one qualifies, the closest one.
 */
public class BioBuzzVision {

    public enum Alliance { RED, BLUE, ANY }

    // ---------------- Tuning values ----------------

    /**
     * How far (inches, measured flat along the floor from the camera) the robot
     * should be from the cell opening when it shoots. Tune this on the field.
     */
    public static double SHOOTING_DISTANCE = 40.0;

    /** How hard the robot corrects each error. Raise to react faster, lower if it wobbles. */
    public static double SPEED_GAIN = 0.02;   // per inch of distance error
    public static double TURN_GAIN = 0.01;    // per degree of bearing to the opening

    /** Speed limits while auto-aiming. */
    public static double MAX_AUTO_SPEED = 0.5;
    public static double MAX_AUTO_TURN = 0.3;

    /** Close enough to call the robot "lined up". */
    public static double DISTANCE_TOLERANCE = 2.0;  // inches
    public static double ANGLE_TOLERANCE = 3.0;     // degrees

    // ---------------- Vision ----------------

    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;

    /** Which alliance's cells to aim at. Set from the TeleOp before Start. */
    public Alliance alliance = Alliance.ANY;

    /** The cluster being tracked this loop, or null if none qualifies. */
    public AprilTagClusterDetection target = null;

    public BioBuzzVision(HardwareMap hardwareMap) {
        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .build();
        // Decimation 2 is a good mix of range and frame rate. Use 3 for faster but shorter range.
        aprilTag.setDecimation(2);
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "launchCam"))
                .addProcessor(aprilTag)
                .build();
    }

    /** Looks for a scorable cell. Call once per loop. Returns true if one is visible. */
    public boolean update() {
        target = null;
        List<AprilTagDetection> detections = aprilTag.getDetections();
        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection)) {
                continue;
            }
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (!isOurAlliance(cluster) || !isRightSideUp(cluster)) {
                continue;
            }
            if (target == null || flatDistance(cluster) < flatDistance(target)) {
                target = cluster;
            }
        }
        return target != null;
    }

    private boolean isOurAlliance(AprilTagClusterDetection cluster) {
        String name = cluster.metadata.name.toUpperCase();
        switch (alliance) {
            case RED:  return name.startsWith("R");
            case BLUE: return name.startsWith("B");
            default:   return true;
        }
    }

    private static boolean isRightSideUp(AprilTagClusterDetection cluster) {
        return Math.abs(cluster.ftcPose.roll) < 90;
    }

    /**
     * Distance to the opening along the floor, ignoring height. The cells are
     * overhead, so the straight-line range would include the height too.
     */
    private static double flatDistance(AprilTagClusterDetection cluster) {
        return Math.hypot(cluster.ftcPose.x, cluster.ftcPose.y);
    }

    /** Distance error in inches (positive means too far away). */
    public double distanceError() {
        return flatDistance(target) - SHOOTING_DISTANCE;
    }

    public double targetFlatDistance() {
        return flatDistance(target);
    }

    public boolean isLinedUp() {
        return target != null
                && Math.abs(distanceError()) < DISTANCE_TOLERANCE
                && Math.abs(target.ftcPose.bearing) < ANGLE_TOLERANCE;
    }

    /**
     * Drives one step toward the shooting position: turns to face the opening
     * and moves to SHOOTING_DISTANCE. Call every loop while the driver holds the
     * aim button. Stops the drive if no cell is visible.
     */
    public void driveToShootingPosition(BioBuzzHardware robot) {
        if (target == null) {
            robot.stopDrive();
            return;
        }
        // Robot-relative: forward +, turn clockwise +.
        // A positive bearing means the opening is to the left, so turn counter-clockwise.
        double forward = Range.clip(distanceError() * SPEED_GAIN, -MAX_AUTO_SPEED, MAX_AUTO_SPEED);
        double turn = Range.clip(-target.ftcPose.bearing * TURN_GAIN, -MAX_AUTO_TURN, MAX_AUTO_TURN);
        robot.driveRobotRelative(forward, 0, turn, 1.0);
    }

    public void close() {
        visionPortal.close();
    }
}
