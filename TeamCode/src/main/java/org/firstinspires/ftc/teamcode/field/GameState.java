package org.firstinspires.ftc.teamcode.field;

import java.util.List;

/** Which cell of which hive is up, with the AprilTags of that cell. */
public enum GameState {
    /** The south cell of the red hive is up. */
    RED_SOUTH(34, 35, 36, 37),
    /** The north cell of the red hive is up. */
    RED_NORTH(30, 31, 32, 33),
    /** The south cell of the blue hive is up. */
    BLUE_SOUTH(38, 39, 40, 41),
    /** The north cell of the blue hive is up. */
    BLUE_NORTH(42, 43, 44, 45);

    private final List<Integer> tagIds;

    GameState(Integer... tagIds) {
        this.tagIds = List.of(tagIds);
    }

    /** Whether any of these tags belongs to this cell. */
    public boolean isState(List<Integer> detectedIds) {
        for (Integer id : detectedIds) {
            if (tagIds.contains(id)) return true;
        }
        return false;
    }
}
