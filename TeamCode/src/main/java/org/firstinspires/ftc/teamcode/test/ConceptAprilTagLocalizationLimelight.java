package org.firstinspires.ftc.teamcode.test;


import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;


import java.util.List;


import static org.firstinspires.ftc.teamcode.Config.*;


@TeleOp(name = "Concept: Limelight Localization", group = "Concept")
public class ConceptAprilTagLocalizationLimelight extends LinearOpMode {


    private Limelight3A limelight;


    @Override
    public void runOpMode() {


        // Initialize Limelight
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT);


        limelight.pipelineSwitch(0);
        limelight.setPollRateHz(100);
        limelight.start();


        telemetry.addData("Limelight", "Initialized");
        telemetry.addData("Status", "Press START");
        telemetry.update();


        waitForStart();


        while (opModeIsActive()) {


            // Get latest Limelight result
            LLResult result = limelight.getLatestResult();


            if (result == null || !result.isValid()) {
                telemetry.addData("Limelight", "No valid result");
                telemetry.update();
                sleep(20);
                continue;
            }


            // Get robot field pose (MegaTag 1)
            Pose3D robotPose = result.getBotpose();


            if (robotPose != null) {


                telemetry.addLine("===== ROBOT FIELD POSE =====");


                telemetry.addData("Robot X",
                        "%.2f inches",
                        robotPose.getPosition().x * 39.3701);


                telemetry.addData("Robot Y",
                        "%.2f inches",
                        robotPose.getPosition().y * 39.3701);


                telemetry.addData("Robot Z",
                        "%.2f inches",
                        robotPose.getPosition().z * 39.3701);


                telemetry.addData("Pitch",
                        "%.2f degrees",
                        robotPose.getOrientation()
                                .getPitch(AngleUnit.DEGREES));


                telemetry.addData("Roll",
                        "%.2f degrees",
                        robotPose.getOrientation()
                                .getRoll(AngleUnit.DEGREES));


                telemetry.addData("Yaw",
                        "%.2f degrees",
                        robotPose.getOrientation()
                                .getYaw(AngleUnit.DEGREES));


            } else {
                telemetry.addData("Robot Pose", "Unavailable");
            }


            // Get individual AprilTag detections
            List<LLResultTypes.FiducialResult> fiducials =
                    result.getFiducialResults();


            telemetry.addLine("\n===== APRILTAG DETECTIONS =====");


            if (fiducials != null && !fiducials.isEmpty()) {


                telemetry.addData("Tags Detected", fiducials.size());


                for (LLResultTypes.FiducialResult fiducial : fiducials) {


                    if (fiducial == null) {
                        continue;
                    }


                    int id = fiducial.getFiducialId();


                    telemetry.addLine("\nTag ID: " + id);


                    telemetry.addData("Target TX", fiducial.getTargetXDegrees());


                    telemetry.addData("Target TY", fiducial.getTargetYDegrees());


                    telemetry.addData("Target Area", fiducial.getTargetArea());


                    // Individual tag-based robot field pose
                    Pose3D tagRobotPose =
                            fiducial.getRobotPoseFieldSpace();


                    if (tagRobotPose != null) {


                        telemetry.addData("Tag Robot X", tagRobotPose.getPosition().x * 39.3701);


                        telemetry.addData("Tag Robot Y", tagRobotPose.getPosition().y * 39.3701);


                        telemetry.addData("Tag Robot Yaw",
                                tagRobotPose.getOrientation()
                                        .getYaw(AngleUnit.DEGREES));
                    }
                }


            } else {
                telemetry.addData("AprilTags", "None detected");
            }


            // Limelight status
            LLStatus status = limelight.getStatus();


            telemetry.addLine("\n===== LIMELIGHT STATUS");
                    telemetry.addData("FPS", status.getFps());
            telemetry.addData("Temperature", status.getTemp());
            telemetry.addData("Pipeline", result.getPipelineIndex());
            telemetry.addData("Staleness", "%.1f ms",
                    result.getStaleness());


            telemetry.update();


            sleep(20);
        }


        limelight.stop();
    }
}