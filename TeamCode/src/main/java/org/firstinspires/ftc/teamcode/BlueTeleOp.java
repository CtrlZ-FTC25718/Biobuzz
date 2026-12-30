package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Blue alliance driving: the same as RedTeleOp, with the same buttons, field coordinates and settings, but it tracks the
 * blue hive and its tags. The fixed start of the PS button is also RedTeleOp.START_X, START_Y and START_HEADING.
 */
@TeleOp(name = "Blue TeleOp")
public class BlueTeleOp extends RedTeleOp {
    @Override
    protected String getColor() {
        return "Blue";
    }

    @Override
    protected GameState getFirstState() {
        return GameState.BLUE_NORTH;
    }
}
