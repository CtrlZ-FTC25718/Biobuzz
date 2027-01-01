package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.field.GameState;

/**
 * Blue alliance driving: the same as {@link RedTeleOp}, with the same buttons, field coordinates and settings, but it tracks the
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
