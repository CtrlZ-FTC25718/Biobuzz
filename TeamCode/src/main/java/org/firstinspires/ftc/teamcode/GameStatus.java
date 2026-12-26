package org.firstinspires.ftc.teamcode;

import java.util.ArrayList;
import java.util.List;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

/**
 * Implementation of Limelight3A for BioBuzz Field State Eval.
 *
 * @author Ctrl+Z
 * @version 1.0
 */
public class GameStatus {

    // Attributes
    private final Limelight3A camera;
    private final String color;

    private GameState state;
    private List<Integer> detectedList;

    public GameStatus(HardwareMap hardwareMap, String color) {

        this.camera = hardwareMap.get(Limelight3A.class, "limelight");
        this.color = color;

        this.state = color.equals("Red")
                ? GameState.RED_SOUTH
                : GameState.BLUE_NORTH;

        // Camera Initialization
        this.camera.pipelineSwitch(0);
        this.camera.start();

        this.updateDetected();
    }

    private void updateDetected() {

        this.detectedList = new ArrayList<>();

        LLResult result = this.camera.getLatestResult();

        if (result == null || !result.isValid()) {
            return;
        }

        List<LLResultTypes.FiducialResult> fiducialResults =
                result.getFiducialResults();

        for (LLResultTypes.FiducialResult fr : fiducialResults) {
            this.detectedList.add(fr.getFiducialId());
        }
    }

    public GameState update() {

        this.updateDetected();

        if (this.color.equals("Red")) {

            if (GameState.RED_SOUTH.isState(this.detectedList)) {
                this.state = GameState.RED_SOUTH;
            } else if (GameState.RED_NORTH.isState(this.detectedList)) {
                this.state = GameState.RED_NORTH;
            } else {
                this.state = null;
            }

        } else {

            if (GameState.BLUE_SOUTH.isState(this.detectedList)) {
                this.state = GameState.BLUE_SOUTH;
            } else if (GameState.BLUE_NORTH.isState(this.detectedList)) {
                this.state = GameState.BLUE_NORTH;
            } else {
                this.state = null;
            }
        }

        return this.state;
    }
}