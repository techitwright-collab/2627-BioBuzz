package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;

/**
 * Field-tunable values saved on the Control Hub, so changes made with the
 * TeleOp tuning mode stick between matches and power cycles (no laptop needed).
 *
 * Saved values:
 *   flywheel  - BioBuzzHardware.FLYWHEEL_TARGET_VELOCITY (ticks/s)
 *   distance  - BioBuzzVision.SHOOTING_DISTANCE (inches)
 *   fwdTpi    - BioBuzzHardware.TICKS_PER_INCH_FORWARD (from Calibrate Distance)
 *   strafeTpi - BioBuzzHardware.TICKS_PER_INCH_STRAFE  (from Calibrate Distance)
 *   map       - BioBuzzShotMap (flywheel speed by distance)
 *
 * The file lives at FIRST/settings/biobuzz_tuning.txt on the Control Hub.
 * Delete it to go back to the defaults in the code.
 */
public class BioBuzzTuning {

    private static final String FILE_NAME = "biobuzz_tuning.txt";

    /** "Ready" is this far below the target speed. */
    public static double READY_MARGIN = 50;

    public static final double FLYWHEEL_STEP = 25;    // ticks/s per press
    public static final double DISTANCE_STEP = 1;     // inches per press

    public static final double FLYWHEEL_MIN = 300, FLYWHEEL_MAX = 2500;
    public static final double DISTANCE_MIN = 10, DISTANCE_MAX = 120;

    private static File file() {
        return AppUtil.getInstance().getSettingsFile(FILE_NAME);
    }

    /** Loads saved values, if any. Call once in init of every OpMode that shoots. */
    public static void load() {
        try {
            File f = file();
            if (!f.exists()) {
                return;
            }
            for (String line : ReadWriteFile.readFile(f).split("\n")) {
                String[] parts = line.trim().split("=");
                if (parts.length != 2) {
                    continue;
                }
                if (parts[0].trim().equals("map")) {
                    BioBuzzShotMap.decode(parts[1]);
                    continue;
                }
                double value = Double.parseDouble(parts[1].trim());
                if (parts[0].trim().equals("flywheel")) {
                    setFlywheel(value);
                } else if (parts[0].trim().equals("distance")) {
                    setDistance(value);
                } else if (parts[0].trim().equals("fwdTpi")) {
                    BioBuzzHardware.TICKS_PER_INCH_FORWARD = Math.max(0, value);
                } else if (parts[0].trim().equals("strafeTpi")) {
                    BioBuzzHardware.TICKS_PER_INCH_STRAFE = Math.max(0, value);
                }
            }
        } catch (Exception e) {
            // A bad file should never stop the robot: keep the defaults.
        }
    }

    /** Saves the current values to the Control Hub. */
    public static void save() {
        try {
            ReadWriteFile.writeFile(file(), String.format("flywheel=%.0f\ndistance=%.1f\nfwdTpi=%.3f\nstrafeTpi=%.3f\nmap=%s\n",
                    BioBuzzHardware.FLYWHEEL_TARGET_VELOCITY, BioBuzzVision.SHOOTING_DISTANCE,
                    BioBuzzHardware.TICKS_PER_INCH_FORWARD, BioBuzzHardware.TICKS_PER_INCH_STRAFE,
                    BioBuzzShotMap.encode()));
        } catch (Exception e) {
            // Ignore: the new values still apply until the robot restarts.
        }
    }

    public static void setFlywheel(double ticksPerSecond) {
        double v = Math.max(FLYWHEEL_MIN, Math.min(FLYWHEEL_MAX, ticksPerSecond));
        BioBuzzHardware.FLYWHEEL_TARGET_VELOCITY = v;
        BioBuzzHardware.FLYWHEEL_READY_VELOCITY = v - READY_MARGIN;
    }

    public static void setDistance(double inches) {
        BioBuzzVision.SHOOTING_DISTANCE = Math.max(DISTANCE_MIN, Math.min(DISTANCE_MAX, inches));
    }
}
