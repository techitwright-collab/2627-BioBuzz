package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * RED "Auto PLUS PARK": same scan / aim / shoot as {@link BioBuzzAuto}, starting on
 * tile C1 (audience wall) with the shooter facing the hive, then parks in
 * the RED LOADING ZONE (A5) using the distance sensor.
 */
@Autonomous(name = "BioBuzz Auto PLUS PARK RED", group = "BioBuzz", preselectTeleOp = "BioBuzz TeleOp")
public class BioBuzzAutoPlusParkRed extends BioBuzzAuto {
    @Override
    protected BioBuzzVision.Alliance alliance() {
        return BioBuzzVision.Alliance.RED;
    }

    @Override
    protected boolean plusPark() {
        return true;
    }
}
