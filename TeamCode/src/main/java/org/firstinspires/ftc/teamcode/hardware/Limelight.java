
package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import org.firstinspires.ftc.teamcode.Config.Alliance;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import static org.firstinspires.ftc.teamcode.Config.*;

public class Limelight {

    //class for INDIVIDUAL detected april tag
    public static class TagObservation {

        public final int id; //the id of tag
        public final Pose3D robotPoseTargetSpace; //the robot's pose relative to the april tag
        public final double targetArea; //the percentage of the image occupied by the tag

        public TagObservation(int id, Pose3D robotPoseTargetSpace, double targetArea) {
            this.id = id;
            this.robotPoseTargetSpace = robotPoseTargetSpace;
            this.targetArea = targetArea;
        }

        public boolean isValid() {return robotPoseTargetSpace != null && Double.isFinite(targetArea) && targetArea > 0;}
    }


    private final Limelight3A limelight;

    private LLResult currentResult;
    private LLResult finalResult;

    private List<TagObservation> tagObservations =
            Collections.emptyList();

    //auto aim variables

    public boolean tagDetected = false;
    public boolean tVisible = false;
    public boolean hasCenterTarget = false;

    public double tx = 0;
    public double ty = 0;

    private static final double CENTERED_TX_THRESHOLD = 4.0;

    public String[] debugString = new String[4];


    public Limelight(HardwareMap hardwareMap) {

        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT);

        limelight.pipelineSwitch(0);
        limelight.setPollRateHz(100);

        start();
    }

    public void start() {
        limelight.start();
    }

    //will update info for both auto aim and localization
    public void update(Alliance.Hive activeHive) {

        currentResult = limelight.getLatestResult();

        //only use the current valid result
        if (currentResult != null && currentResult.isValid()) {
            finalResult = currentResult;
        } else {
            finalResult = null;
        }

        //refresh localization info
        updateTagObservations();

        //refresh auto aim info
        tagDetected = getBestTVisible(activeHive);

        double centerTX = getBestTX(activeHive);

        hasCenterTarget = Double.isFinite(centerTX);

        tx = hasCenterTarget ? centerTX : 0;

        tVisible = hasCenterTarget && Math.abs(centerTX) <= CENTERED_TX_THRESHOLD;

        ty = hasCenterTarget ? finalResult.getTy() : 0;
    }

    //fetches april tags info like robot pose relative to said tag
    //gathered info should be used by LocalizationController
    private void updateTagObservations() {

        if (finalResult == null) {
            tagObservations = Collections.emptyList();
            return;
        }

        List<LLResultTypes.FiducialResult> fiducials = finalResult.getFiducialResults();

        if (fiducials == null || fiducials.isEmpty()) {
            tagObservations = Collections.emptyList();
            return;
        }

        List<TagObservation> observations = new ArrayList<>();

        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            if (fiducial == null) {
                continue;
            }

            Pose3D robotPose = fiducial.getRobotPoseTargetSpace();

            double area = fiducial.getTargetArea();

            if (robotPose == null) {
                continue;
            }

            observations.add(
                    new TagObservation(
                            fiducial.getFiducialId(),
                            robotPose,
                            area
                    )
            );
        }

        //makes observed tags immutable
        tagObservations = Collections.unmodifiableList(observations);
    }

    //returns tags observation to LocalizationController.java to use
    public List<TagObservation> getTagObservations() {
        return tagObservations;
    }

    //whether the limelight currently has a valid result
    public boolean hasValidResult() {
        return finalResult != null;
    }

    //auto aim filtering
    public boolean isActiveHiveTag(int id, Alliance.Hive activeHive) {
        return activeHive != null && activeHive.allTagIds.contains(id);
    }

    public boolean isMiddleTag(int id, Alliance.Hive activeHive) {
        return activeHive != null && activeHive.middleTagIds.contains(id);
    }

     //checks if any detected tags belong to the active hive
    public boolean getBestTVisible(Alliance.Hive activeHive) {

        if (finalResult == null || activeHive == null) {
            return false;
        }

        List<LLResultTypes.FiducialResult> fiducials = finalResult.getFiducialResults();

        if (fiducials == null || fiducials.isEmpty()) {
            return false;
        }

        for (LLResultTypes.FiducialResult fiducial : fiducials) {

            if (isActiveHiveTag(fiducial.getFiducialId(), activeHive)) {
                return true;
            }
        }

        return false;
    }

    //find average tx from middle tags
    public double getBestTX(Alliance.Hive activeHive) {

        if (finalResult == null || activeHive == null) { //nan if both middle tags not visible
            return Double.NaN;
        }

        List<LLResultTypes.FiducialResult> fiducials = finalResult.getFiducialResults();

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

        //only trust the center when both middle tags are detected
        if (middleCount >= 2) {
            return middleAverage / middleCount;
        }

        return Double.NaN;
    }

    public double getFaceRatio(Alliance.Hive hive) {
        if (hive == null) return Double.NaN;
        double total = 0;
        int count = 0;
        for (TagObservation tag : tagObservations) {
            if (!tag.isValid() || !hive.allTagIds.contains(tag.id)) continue;
            double x = tag.robotPoseTargetSpace.getPosition().x;
            double y = tag.robotPoseTargetSpace.getPosition().y;
            double z = tag.robotPoseTargetSpace.getPosition().z;
            double distance = Math.sqrt(x * x + y * y + z * z);
            if (distance <= 0) continue;
            total += Math.abs(z) / distance;
            count++;
        }
        return count == 0 ? Double.NaN : total / count;
    }

    //returns how the time between now and the last limelight result in milliseconds
    public double getResultStalenessMs() {
        if (finalResult == null) {
            return Double.POSITIVE_INFINITY;
        }

        return finalResult.getStaleness();
    }

    public void stop() {

        limelight.stop();

        currentResult = null;
        finalResult = null;

        tagObservations = Collections.emptyList();

        tagDetected = false;
        tVisible = false;
        hasCenterTarget = false;

        tx = 0;
        ty = 0;
    }
}
