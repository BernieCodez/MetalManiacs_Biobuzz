package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;
import static org.firstinspires.ftc.teamcode.Config.*;

import java.util.List;

public class Limelight {
    private Limelight3A limelight;
    private LLResult currentResult;
    private LLResult lastGoodResult;
    private LLResult finalResult;

    private long lastGoodTime = 0;

    public boolean tagDetected = false;
    public boolean tVisible = false;
    public boolean hasCenterTarget = false;

    public double tx;
    public double ty;

    private static final double CENTERED_TX_THRESHOLD = 4.0;
    public String[] debugString = new String[4];

    public Limelight(HardwareMap hardwareMap){
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT);
        limelight.pipelineSwitch(0); //set pipeline index
        limelight.setPollRateHz(100);
        start();
    }

    public void start(){limelight.start();}



    public void update(Alliance.Hive activeHive) {

        currentResult = limelight.getLatestResult();

        if (currentResult != null && currentResult.isValid()) { //if limelight gets valid tag data
            finalResult = currentResult; //update final results
        } else {
            finalResult = null;
        }

        //check if hive belong to active hive
        tagDetected = getBestTVisible(activeHive);

        //find the center using the middle tag pair
        double centerTX = getBestTX(activeHive);

        //valid center measurement exists
        hasCenterTarget = Double.isFinite(centerTX);

        tx = hasCenterTarget ? centerTX : 0;

        //check if the target close enough to the camera center
        tVisible = hasCenterTarget &&
                Math.abs(centerTX) <= CENTERED_TX_THRESHOLD;

        ty = hasCenterTarget ? finalResult.getTy() : 0;
    }


    public boolean isActiveHiveTag(int id, Alliance.Hive activeHive){ return activeHive.allTagIds.contains(id);}

    public boolean isMiddleTag(int id, Alliance.Hive activeHive){return activeHive.middleTagIds.contains(id);}

    public boolean getBestTVisible(Alliance.Hive activeHive){
        if (finalResult == null) { //safety checks in case finalResult is null
            return false;
        }
        List<LLResultTypes.FiducialResult> fiducials = finalResult.getFiducialResults();
        if (fiducials == null || fiducials.isEmpty()) {//return 0 if no tags
            return false;
        }
        for (LLResultTypes.FiducialResult fiducial : fiducials) {

            if (isActiveHiveTag(fiducial.getFiducialId(), activeHive)) {
                return true;
            }
        }
        return false;
    }


    public double getBestTX(Alliance.Hive activeHive) {
        if (finalResult == null) {
            return Double.NaN;
        }

        List<LLResultTypes.FiducialResult> fiducials =
                finalResult.getFiducialResults();

        if (fiducials == null || fiducials.isEmpty()) {
            return Double.NaN;
        }

        double middleAverage = 0;
        int middleCount = 0;

        for (LLResultTypes.FiducialResult fiducial : fiducials) {

            int id = fiducial.getFiducialId();

            if (!isActiveHiveTag(id, activeHive)) {
                continue;
            }

            if (isMiddleTag(id, activeHive)) {
                middleAverage += fiducial.getTargetXDegrees();
                middleCount++;
            }
        }

        //only trust the center when BOTH middle tags are detected.
        if (middleCount >= 2) {
            return middleAverage / middleCount;
        }

        //not enough information to reliably determine the center.
        return Double.NaN;
    }



    public void stop(){limelight.stop();}
}
