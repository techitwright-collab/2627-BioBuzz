package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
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

    /**
     * True when launchCam (and the shooter) face out the BACK of the robot, so
     * moving toward the tags means driving backward. Tested on the robot: with
     * this false, auto-aim drove away from the tags.
     */
    public static boolean CAMERA_FACES_BACKWARD = true;

    /** How hard the robot corrects each error. Raise to react faster, lower if it wobbles. */
    public static double SPEED_GAIN = 0.02;   // per inch of distance error
    public static double TURN_GAIN = 0.01;    // per degree of bearing to the opening

    /** Speed limits while auto-aiming. */
    public static double MAX_AUTO_SPEED = 0.4;
    public static double MAX_AUTO_TURN = 0.3;

    /**
     * Biggest change in drive or turn power allowed per loop. Keeps auto-aim
     * from jerking when it starts, stops or changes direction.
     */
    public static double MAX_POWER_STEP = 0.04;

    /**
     * If the camera loses the tags for less than this many seconds, keep using
     * the last view instead of slamming to a stop.
     */
    public static double LOST_TAG_HOLD_SECONDS = 0.3;

    /** Close enough to call the robot "lined up". */
    public static double DISTANCE_TOLERANCE = 2.0;  // inches
    public static double ANGLE_TOLERANCE = 3.0;     // degrees

    /**
     * Aim offset in degrees. Positive = shots go more to the RIGHT (as seen from
     * behind the shooter), negative = more LEFT. Tune with G2 SHARE + bumpers.
     */
    public static double AIM_OFFSET_DEG = 0.0;

    /** Bearing error after the aim offset (positive = opening is to the left). */
    public double aimError() {
        return target.ftcPose.bearing - AIM_OFFSET_DEG;
    }

    // ---------------- Vision ----------------

    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;

    /** Which alliance's cells to aim at. Set from the TeleOp before Start. */
    public Alliance alliance = Alliance.ANY;

    /** The cluster being tracked this loop, or null if none qualifies. */
    public AprilTagClusterDetection target = null;

    /** True when target is the last good view because the tags just dropped out. */
    public boolean usingLastView = false;

    /** What auto-aim did on the last loop, for telemetry. */
    public String aimStatus = "idle";

    private AprilTagClusterDetection lastTarget = null;
    private final ElapsedTime sinceSeen = new ElapsedTime();
    private final ElapsedTime sinceAimLoop = new ElapsedTime();
    private double aimForward = 0;
    private double aimTurn = 0;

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
        usingLastView = false;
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
        if (target != null) {
            lastTarget = target;
            sinceSeen.reset();
        } else if (lastTarget != null && sinceSeen.seconds() < LOST_TAG_HOLD_SECONDS) {
            target = lastTarget;
            usingLastView = true;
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
                && Math.abs(aimError()) < ANGLE_TOLERANCE;
    }

    /**
     * Drives one step toward the shooting position: turns to face the opening
     * and moves to SHOOTING_DISTANCE. Call every loop while the driver holds the
     * aim button. Stops the drive if no cell is visible.
     */
    public void driveToShootingPosition(BioBuzzHardware robot) {
        // Starting a new press of the aim button: ramp up from zero.
        if (sinceAimLoop.seconds() > 0.2) {
            aimForward = 0;
            aimTurn = 0;
        }
        sinceAimLoop.reset();

        double wantForward = 0;
        double wantTurn = 0;
        if (target == null) {
            aimStatus = "tags not visible - stopping";
        } else if (isLinedUp()) {
            aimStatus = "LINED UP";
        } else {
            // Robot-relative: forward +, turn clockwise +.
            // A positive bearing means the opening is to the left, so turn counter-clockwise.
            wantForward = Range.clip(distanceError() * SPEED_GAIN, -MAX_AUTO_SPEED, MAX_AUTO_SPEED);
            if (CAMERA_FACES_BACKWARD) {
                wantForward = -wantForward;
            }
            wantTurn = Range.clip(-aimError() * TURN_GAIN, -MAX_AUTO_TURN, MAX_AUTO_TURN);
            aimStatus = String.format("%s %s%s",
                    distanceError() > 0 ? "closing in" : "backing off",
                    wantTurn > 0 ? "turning right" : "turning left",
                    usingLastView ? " (tags flickered, using last view)" : "");
        }

        // Ease toward the wanted power instead of jumping to it.
        aimForward += Range.clip(wantForward - aimForward, -MAX_POWER_STEP, MAX_POWER_STEP);
        aimTurn += Range.clip(wantTurn - aimTurn, -MAX_POWER_STEP, MAX_POWER_STEP);
        robot.driveRobotRelative(aimForward, 0, aimTurn, 1.0);
    }

    public void close() {
        visionPortal.close();
    }
}
