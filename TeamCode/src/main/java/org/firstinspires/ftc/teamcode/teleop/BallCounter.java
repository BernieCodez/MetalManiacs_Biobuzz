
package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class BallCounter {

    // Limelight camera
    private Limelight3A limelight;

    // Ball counting
    public int ballCount = 0;
    final int maxBalls = 4;

    boolean ballDetected = false;
    boolean previousBallDetected = false;

    // Constructor
    public BallCounter(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();
    }
    public boolean hasValidResult() {
        LLResult result = limelight.getLatestResult();
        return result != null && result.isValid();
    }

    // Get data from Limelight
    public double[] getDetectionData() {
        LLResult result = limelight.getLatestResult();

        if (result == null) {
            return new double[0];
        }

        double[] data = result.getPythonOutput();

        if (data == null || data.length == 0) {
            return new double[0];
        }

        return data;
    }
    public String getPythonOutputDebug() {
        LLResult result = limelight.getLatestResult();

        if (result == null) {
            return "No result";
        }

        double[] data = result.getPythonOutput();

        if (data == null) {
            return "No Python output";
        }

        return java.util.Arrays.toString(data);
    }
    public int getPythonOutputLength() {
        LLResult result = limelight.getLatestResult();

        if (result == null) {
            return -1;
        }

        double[] data = result.getPythonOutput();

        return data == null ? -1 : data.length;
    }
    public int getPipelineIndex() {
        LLResult result = limelight.getLatestResult();

        if (result == null) {
            return -1;
        }

        return result.getPipelineIndex();
    }
    public boolean isResultNull() {
        return limelight.getLatestResult() == null;
    }

    // Get number of detections
    public int getDetectionCount() {
        double[] data = getDetectionData();

        if (data.length == 0) {
            return 0;
        }

        return (int) data[0];
    }

    // Convert color ID into color name
    public String getBallColor(int colorID) {
        switch (colorID) {
            case 1:
                return "Yellow";
            case 2:
                return "Red";
            case 3:
                return "Blue";
            default:
                return "Unknown";
        }
    }

    // Get colors of all currently detected balls
    public String[] getDetectedBallColors() {
        double[] data = getDetectionData();

        if (data.length == 0) {
            return new String[0];
        }

        int count = Math.min(
                (int) data[0],
                (data.length - 1) / 4
        );

        String[] colors = new String[count];

        for (int i = 0; i < count; i++) {
            int colorID = (int) data[1 + 4 * i];
            colors[i] = getBallColor(colorID);
        }

        return colors;
    }

    // Count a ball entering the intake
    public void update(boolean detected) {
        ballDetected = detected;

        if (ballDetected && !previousBallDetected
                && ballCount < maxBalls) {
            ballCount++;
        }

        previousBallDetected = ballDetected;
    }

    public boolean isFull() {
        return ballCount >= maxBalls;
    }

    public void reset() {
        ballCount = 0;
        ballDetected = false;
        previousBallDetected = false;
    }

    public void recordShot() {
        if (ballCount > 0) {
            ballCount--;
        }
    }

    public void stopCamera() {
        limelight.stop();
    }
}
