package org.firstinspires.ftc.teamcode;

import java.util.List;

public enum GameState {
    RED_SOUTH(List.of(34, 35, 36, 37)),
    RED_NORTH(List.of(30, 31, 32, 33)),
    BLUE_SOUTH(List.of(38, 39, 40, 41)),
    BLUE_NORTH(List.of(42, 43, 44, 45));

    public final List<Integer> validIDList;

    private GameState(List<Integer> IDList) {
        this.validIDList = IDList;
    }

    public boolean isState(List<Integer> detectedList) {
        for (Integer detected : detectedList) {
            if (validIDList.contains(detected)) {
                return true;
            }
        }
        return false;
    }
}
