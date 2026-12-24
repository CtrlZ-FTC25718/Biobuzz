package org.firstinspires.ftc.teamcode;

import java.util.List;

public enum GameState {
    RED_SOUTH(List.of(42, 43, 44, 45)),
    RED_NORTH((List.of(38, 39, 40, 41)),
    BLUE_SOUTH((List.of(46, 47, 48, 49)),
    BLUE_NORTH((List.of(50, 51, 52, 53));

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
