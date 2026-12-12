package org.firstinspires.ftc.teamcode;

import java.util.Map;
import java.util.TreeMap;

/**
 * Shooting calibration map: flywheel speed (ticks/s) for each camera distance (in).
 *
 * Record points in TeleOp: drive to a distance, hold gamepad 2 SHARE, tune the speed
 * with dpad up/down until shots go in, then press CROSS (still holding SHARE) to save
 * that distance + speed. Do 3-5 distances (close, middle, far). Between points the
 * speed is filled in along a straight line; past the ends it uses the end point.
 * SHARE + TRIANGLE clears the map. With fewer than 2 points the map is off and the
 * single flywheel speed is used, same as before.
 *
 * Saved on the robot with the other tuning values ("map=30.0:1100,42.0:1150").
 */
public class BioBuzzShotMap {

    /** Recording a point within this many inches of an old one replaces it. */
    public static double MERGE_INCHES = 3.0;

    private static final TreeMap<Double, Double> points = new TreeMap<>();

    public static int size() {
        return points.size();
    }

    public static boolean isOn() {
        return points.size() >= 2;
    }

    public static void clear() {
        points.clear();
    }

    public static void addPoint(double inches, double ticksPerSecond) {
        Double near = null;
        for (Double d : points.keySet()) {
            if (Math.abs(d - inches) < MERGE_INCHES) {
                near = d;
            }
        }
        if (near != null) {
            points.remove(near);
        }
        points.put(inches, ticksPerSecond);
    }

    /** Flywheel speed for a distance, or {@code fallback} if the map is off. */
    public static double speedFor(double inches, double fallback) {
        if (!isOn()) {
            return fallback;
        }
        Map.Entry<Double, Double> low = points.floorEntry(inches);
        Map.Entry<Double, Double> high = points.ceilingEntry(inches);
        if (low == null) {
            return high.getValue();
        }
        if (high == null || high.getKey().equals(low.getKey())) {
            return low.getValue();
        }
        double t = (inches - low.getKey()) / (high.getKey() - low.getKey());
        return low.getValue() + t * (high.getValue() - low.getValue());
    }

    /** For the tuning file, e.g. "30.0:1100,42.0:1150". */
    public static String encode() {
        StringBuilder sb = new StringBuilder();
        for (Map.Entry<Double, Double> e : points.entrySet()) {
            if (sb.length() > 0) {
                sb.append(',');
            }
            sb.append(String.format("%.1f:%.0f", e.getKey(), e.getValue()));
        }
        return sb.toString();
    }

    public static void decode(String text) {
        points.clear();
        for (String pair : text.split(",")) {
            String[] parts = pair.trim().split(":");
            if (parts.length == 2) {
                try {
                    points.put(Double.parseDouble(parts[0]), Double.parseDouble(parts[1]));
                } catch (NumberFormatException e) {
                    // Skip a bad entry.
                }
            }
        }
    }
}
