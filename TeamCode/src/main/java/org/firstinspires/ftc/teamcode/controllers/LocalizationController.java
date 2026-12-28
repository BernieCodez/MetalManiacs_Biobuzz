
package org.firstinspires.ftc.teamcode.controllers;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import org.firstinspires.ftc.teamcode.Config.HiveId;
import org.firstinspires.ftc.teamcode.Config.HiveSide;
import org.firstinspires.ftc.teamcode.Config.HiveState;
import org.firstinspires.ftc.teamcode.Config.TagGeometry;
import org.firstinspires.ftc.teamcode.hardware.Limelight;
import org.firstinspires.ftc.teamcode.test.localization.LocalizationTuner;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

import static org.firstinspires.ftc.teamcode.Config.*;

public class LocalizationController {

    private final Follower follower;
    private final Limelight limelight;

    private final ElapsedTime updateTimer = new ElapsedTime();

    private Pose estimatedPose = null;

    private String selectedState = "NONE";
    private String status = "WAITING";

    private int acceptedTags = 0;
    private int rejectedTags = 0;

    private double averageError = 0;

    private long lastProcessedTime = 0;

    private List<TagEstimate> estimates =
            Collections.emptyList();


    // Represents one robot pose calculated from one AprilTag.
    private static class TagEstimate {

        final int id;
        final Pose pose;
        final double area;

        TagEstimate(int id, Pose pose, double area) {
            this.id = id;
            this.pose = pose;
            this.area = area;
        }
    }


    private static class StateSolution {

        final HiveState redState;
        final HiveState blueState;

        final List<TagEstimate> estimates;

        final Pose pose;
        final double score;

        StateSolution(
                HiveState redState,
                HiveState blueState,
                List<TagEstimate> estimates,
                Pose pose,
                double score
        ) {
            this.redState = redState;
            this.blueState = blueState;
            this.estimates = estimates;
            this.pose = pose;
            this.score = score;
        }
    }


    public LocalizationController(Limelight limelight, Follower follower) {
        this.follower = follower;
        this.limelight = limelight;

        updateTimer.reset();
    }


    // Call once per OpMode loop, AFTER limelight.update().
    public void update() {

        if (!LocalizationTuner.ENABLED) {
            status = "DISABLED";
            return;
        }

        if (!limelight.hasValidResult()) {
            status = "NO RESULT";
            return;
        }

        double age = limelight.getResultStalenessMs();

        if (age > LocalizationTuner.MAX_RESULT_AGE_MS) {
            status = "STALE RESULT";
            return;
        }

        long now = System.currentTimeMillis();

        if (now - lastProcessedTime <
                LocalizationTuner.MIN_UPDATE_INTERVAL_MS) {
            return;
        }

        lastProcessedTime = now;

        List<Limelight.TagObservation> observations =
                limelight.getTagObservations();

        if (observations == null || observations.isEmpty()) {
            status = "NO TAGS";
            return;
        }

        Pose pinpointPose = follower.pose();

        List<StateSolution> solutions = new ArrayList<>();

        for (HiveState redState : HiveState.values()) {
            for (HiveState blueState : HiveState.values()) {

                StateSolution solution = evaluateState(
                        observations,
                        redState,
                        blueState,
                        pinpointPose
                );

                if (solution != null) {
                    solutions.add(solution);
                }
            }
        }

        if (solutions.isEmpty()) {
            status = "NO CONSENSUS";
            return;
        }

        solutions.sort(
                Comparator.comparingDouble(solution -> solution.score)
        );

        StateSolution best = solutions.get(0);

        selectedState =
                "RED " + best.redState +
                        " | BLUE " + best.blueState;

        estimatedPose = best.pose;

        estimates = best.estimates;

        acceptedTags = best.estimates.size();

        rejectedTags = observations.size() - acceptedTags;

        averageError = best.score;

        status = "VALID ESTIMATE";

        if (LocalizationTuner.ENABLE_POSE_CORRECTION
                && acceptedTags >= LocalizationTuner.MIN_TAGS_FOR_CORRECTION) {
            applyCorrection(best.pose);
        }
    }


    private StateSolution evaluateState(
            List<Limelight.TagObservation> observations,
            HiveState redState,
            HiveState blueState,
            Pose pinpointPose
    ) {

        currentRedState = redState;
        currentBlueState = blueState;

        List<TagEstimate> candidates = new ArrayList<>();

        for (Limelight.TagObservation observation : observations) {

            if (observation == null || !observation.isValid()) {
                continue;
            }

            if (observation.targetArea <
                    LocalizationTuner.MIN_TARGET_AREA) {
                continue;
            }

            TagGeometry geometry = getTagGeometry(
                    observation.id,
                    redState,
                    blueState
            );

            if (geometry == null) {
                continue;
            }

            Pose robotPose = calculateRobotPose(
                    observation,
                    geometry
            );

            if (robotPose == null) {
                continue;
            }

            candidates.add(
                    new TagEstimate(
                            observation.id,
                            robotPose,
                            observation.targetArea
                    )
            );
        }

        if (candidates.isEmpty()) {
            return null;
        }

        // Find the median-based consensus.
        List<TagEstimate> consensus = filterOutliers(candidates);

        if (consensus.isEmpty()) {
            return null;
        }

        Pose average = averagePoses(consensus);

        double score = calculateScore(
                consensus,
                average,
                pinpointPose
        );

        if (score == Double.POSITIVE_INFINITY) {
            return null;
        }

        return new StateSolution(
                redState,
                blueState,
                consensus,
                average,
                score
        );
    }


    // Converts the Limelight target-space robot pose into
    // a Pedro field-space pose.
    private Pose calculateRobotPose(
            Limelight.TagObservation observation,
            TagGeometry tag
    ) {

        try {

            double[] position = {
                    observation.robotPoseTargetSpace
                            .getPosition().x
                            * LocalizationTuner.POSITION_SCALE,

                    observation.robotPoseTargetSpace
                            .getPosition().y
                            * LocalizationTuner.POSITION_SCALE,

                    observation.robotPoseTargetSpace
                            .getPosition().z
                            * LocalizationTuner.POSITION_SCALE
            };

            double yaw = Math.toRadians(
                    observation.robotPoseTargetSpace
                            .getOrientation()
                            .getYaw(AngleUnit.DEGREES)
                            * LocalizationTuner.YAW_SIGN
                            + LocalizationTuner.YAW_OFFSET
            );

            double pitch = Math.toRadians(
                    observation.robotPoseTargetSpace
                            .getOrientation()
                            .getPitch(AngleUnit.DEGREES)
                            * LocalizationTuner.PITCH_SIGN
                            + LocalizationTuner.PITCH_OFFSET
            );

            double roll = Math.toRadians(
                    observation.robotPoseTargetSpace
                            .getOrientation()
                            .getRoll(AngleUnit.DEGREES)
                            * LocalizationTuner.ROLL_SIGN
                            + LocalizationTuner.ROLL_OFFSET
            );

            double tagTilt = getTagTilt(tag);

            double heading = tag.tagXAxisHeadingRadians
                    + LocalizationTuner.TAG_HEADING_OFFSET;

            if (tag.side == HiveSide.OPPOSITE) {
                heading *= LocalizationTuner.OPPOSITE_HEADING_SIGN;
            }

            // Build the field-to-tag rotation matrix.
            double[][] fieldTagRotation =
                    getTagRotation(heading, tagTilt);

            // Robot orientation relative to tag.
            double[][] tagRobotRotation =
                    rotationZ(yaw);

            tagRobotRotation = multiply(
                    tagRobotRotation,
                    rotationY(pitch)
            );

            tagRobotRotation = multiply(
                    tagRobotRotation,
                    rotationX(roll)
            );

            // Translation: tag origin + rotated robot translation.
            double[] fieldTranslation = multiply(
                    fieldTagRotation,
                    position
            );

            double[] tagPosition = {
                    tag.x,
                    tag.y,
                    tag.z
            };

            for (int i = 0; i < 3; i++) {
                fieldTranslation[i] += tagPosition[i];
            }

            // Robot orientation in field coordinates.
            double[][] fieldRobotRotation = multiply(
                    fieldTagRotation,
                    tagRobotRotation
            );

            double robotHeading = Math.atan2(
                    fieldRobotRotation[1][0],
                    fieldRobotRotation[0][0]
            );

            if (!Double.isFinite(fieldTranslation[0])
                    || !Double.isFinite(fieldTranslation[1])
                    || !Double.isFinite(robotHeading)) {
                return null;
            }

            return new Pose(
                    fieldTranslation[0],
                    fieldTranslation[1],
                    robotHeading
            );

        } catch (Exception e) {
            return null;
        }
    }


    // Seesaw rotation is around the field X-axis.
    private double getTagTilt(TagGeometry tag) {

        HiveState state = tag.hive == HiveId.RED
                ? currentRedState
                : currentBlueState;

        return Math.toRadians(
                state == HiveState.AUDIENCE_DOWN
                        ? LocalizationTuner.HIVE_TILT_DEGREES
                        : -LocalizationTuner.HIVE_TILT_DEGREES
        );
    }


    // The current state is set during candidate evaluation.
    private HiveState currentRedState =
            HiveState.AUDIENCE_DOWN;

    private HiveState currentBlueState =
            HiveState.AUDIENCE_DOWN;


    private double[][] getTagRotation(
            double heading,
            double tilt
    ) {

        // At zero tilt, tag +X follows the cluster heading,
        // tag +Y points downward in the image plane,
        // tag +Z points outward from the underside.

        double c = Math.cos(heading);
        double s = Math.sin(heading);

        double[][] base = {
                {c, s, 0},
                {s, -c, 0},
                {0, 0, -1}
        };

        return multiply(rotationX(tilt), base);
    }


    private List<TagEstimate> filterOutliers(
            List<TagEstimate> candidates
    ) {

        if (candidates.size() <= 1) {
            return candidates;
        }

        Pose center = averagePoses(candidates);

        List<TagEstimate> result = new ArrayList<>();

        for (TagEstimate estimate : candidates) {

            double distance = Math.hypot(
                    estimate.pose.x() - center.x(),
                    estimate.pose.y() - center.y()
            );

            double headingError = Math.abs(
                    normalizeAngle(
                            estimate.pose.heading()
                                    - center.heading()
                    )
            );

            if (distance <= LocalizationTuner.MAX_TAG_POSITION_ERROR
                    && headingError <= Math.toRadians(
                    LocalizationTuner.MAX_TAG_HEADING_ERROR
            )) {

                result.add(estimate);
            }
        }

        return result;
    }


    private Pose averagePoses(List<TagEstimate> candidates) {

        double x = 0;
        double y = 0;

        double sin = 0;
        double cos = 0;

        double totalWeight = 0;

        for (TagEstimate estimate : candidates) {

            double weight = Math.max(0.01, estimate.area);

            x += estimate.pose.x() * weight;
            y += estimate.pose.y() * weight;

            sin += Math.sin(estimate.pose.heading()) * weight;
            cos += Math.cos(estimate.pose.heading()) * weight;

            totalWeight += weight;
        }

        return new Pose(
                x / totalWeight,
                y / totalWeight,
                Math.atan2(sin, cos)
        );
    }


    private double calculateScore(
            List<TagEstimate> estimates,
            Pose average,
            Pose pinpoint
    ) {

        double score = 0;

        for (TagEstimate estimate : estimates) {

            double distance = Math.hypot(
                    estimate.pose.x() - average.x(),
                    estimate.pose.y() - average.y()
            );

            double headingError = Math.abs(
                    normalizeAngle(
                            estimate.pose.heading()
                                    - average.heading()
                    )
            );

            score += distance + headingError * 10;
        }

        double pinpointDistance = Math.hypot(
                average.x() - pinpoint.x(),
                average.y() - pinpoint.y()
        );

        double pinpointHeadingError = Math.abs(
                normalizeAngle(
                        average.heading()
                                - pinpoint.heading()
                )
        );

        if (pinpointDistance >
                LocalizationTuner.MAX_ODOMETRY_POSITION_ERROR
                || pinpointHeadingError >
                Math.toRadians(
                        LocalizationTuner.MAX_ODOMETRY_HEADING_ERROR
                )) {
            return Double.POSITIVE_INFINITY;
        }

        score += pinpointDistance;
        score += pinpointHeadingError * 10;

        return score / estimates.size();
    }


    private void applyCorrection(Pose visionPose) {

        Pose current = follower.pose();

        double dx = visionPose.x() - current.x();
        double dy = visionPose.y() - current.y();

        double distance = Math.hypot(dx, dy);

        double headingDifference = normalizeAngle(
                visionPose.heading() - current.heading()
        );

        if (distance > LocalizationTuner.MAX_CORRECTION_DISTANCE
                || Math.abs(headingDifference) >
                Math.toRadians(
                        LocalizationTuner.MAX_CORRECTION_HEADING
                )) {
            status = "CORRECTION REJECTED";
            return;
        }

        double x = current.x()
                + dx * LocalizationTuner.POSITION_BLEND;

        double y = current.y()
                + dy * LocalizationTuner.POSITION_BLEND;

        double heading = current.heading()
                + headingDifference * LocalizationTuner.HEADING_BLEND;

        follower.setPose(new Pose(x, y, heading));
    }


    // MATRIX UTILITIES

    private static double[][] rotationX(double a) {

        double c = Math.cos(a);
        double s = Math.sin(a);

        return new double[][] {
                {1, 0, 0},
                {0, c, -s},
                {0, s, c}
        };
    }


    private static double[][] rotationY(double a) {

        double c = Math.cos(a);
        double s = Math.sin(a);

        return new double[][] {
                {c, 0, s},
                {0, 1, 0},
                {-s, 0, c}
        };
    }


    private static double[][] rotationZ(double a) {

        double c = Math.cos(a);
        double s = Math.sin(a);

        return new double[][] {
                {c, -s, 0},
                {s, c, 0},
                {0, 0, 1}
        };
    }


    private static double[][] multiply(
            double[][] a,
            double[][] b
    ) {

        double[][] result = new double[3][3];

        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                for (int k = 0; k < 3; k++) {
                    result[i][j] += a[i][k] * b[k][j];
                }
            }
        }

        return result;
    }


    private static double[] multiply(
            double[][] matrix,
            double[] vector
    ) {

        double[] result = new double[3];

        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                result[i] += matrix[i][j] * vector[j];
            }
        }

        return result;
    }


    private static double normalizeAngle(double angle) {

        while (angle > Math.PI) {
            angle -= 2 * Math.PI;
        }

        while (angle < -Math.PI) {
            angle += 2 * Math.PI;
        }

        return angle;
    }


    // TELEMETRY

    public void addTelemetry(Telemetry telemetry) {

        telemetry.addData("Localization Status", status);

        telemetry.addData("Selected Hive States", selectedState);

        telemetry.addData("Accepted Tags", acceptedTags);

        telemetry.addData("Rejected Tags", rejectedTags);

        telemetry.addData("Consensus Score", "%.2f", averageError);

        if (estimatedPose != null) {

            telemetry.addData(
                    "Vision X",
                    "%.2f",
                    estimatedPose.x()
            );

            telemetry.addData(
                    "Vision Y",
                    "%.2f",
                    estimatedPose.y()
            );

            telemetry.addData(
                    "Vision Heading",
                    "%.2f",
                    Math.toDegrees(estimatedPose.heading())
            );
        }

        if (LocalizationTuner.DEBUG_TAGS) {

            for (TagEstimate estimate : estimates) {

                telemetry.addData(
                        "Tag " + estimate.id,
                        "(%.2f, %.2f, %.1f)",
                        estimate.pose.x(),
                        estimate.pose.y(),
                        Math.toDegrees(estimate.pose.heading())
                );
            }
        }
    }


    public Pose getEstimatedPose() {
        return estimatedPose;
    }

    public boolean hasValidEstimate() {
        return estimatedPose != null && status.equals("VALID ESTIMATE");
    }

    public String getStatus() {
        return status;
    }

    public int getAcceptedTags() {
        return acceptedTags;
    }
}
