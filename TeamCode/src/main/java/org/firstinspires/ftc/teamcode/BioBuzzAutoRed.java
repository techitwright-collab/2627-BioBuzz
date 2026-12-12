package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED alliance version of {@link BioBuzzAuto}. */
@Autonomous(name = "BioBuzz Auto RED", group = "BioBuzz", preselectTeleOp = "BioBuzz TeleOp")
public class BioBuzzAutoRed extends BioBuzzAuto {
    @Override
    protected BioBuzzVision.Alliance alliance() {
        return BioBuzzVision.Alliance.RED;
    }
}
