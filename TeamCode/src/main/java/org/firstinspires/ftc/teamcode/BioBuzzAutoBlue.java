package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE alliance version of {@link BioBuzzAuto}. */
@Autonomous(name = "BioBuzz Auto BLUE", group = "BioBuzz", preselectTeleOp = "BioBuzz TeleOp")
public class BioBuzzAutoBlue extends BioBuzzAuto {
    @Override
    protected BioBuzzVision.Alliance alliance() {
        return BioBuzzVision.Alliance.BLUE;
    }
}
