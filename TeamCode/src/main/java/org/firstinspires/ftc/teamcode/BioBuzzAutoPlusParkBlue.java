package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * BLUE "Auto PLUS PARK": same scan / aim / shoot as {@link BioBuzzAuto}, starting on
 * tile D6 (back wall) with the shooter facing the hive, then parks in
 * the BLUE LOADING ZONE (F2) using the distance sensor.
 */
@Autonomous(name = "BioBuzz Auto PLUS PARK BLUE", group = "BioBuzz", preselectTeleOp = "BioBuzz TeleOp")
public class BioBuzzAutoPlusParkBlue extends BioBuzzAuto {
    @Override
    protected BioBuzzVision.Alliance alliance() {
        return BioBuzzVision.Alliance.BLUE;
    }

    @Override
    protected boolean plusPark() {
        return true;
    }
}
