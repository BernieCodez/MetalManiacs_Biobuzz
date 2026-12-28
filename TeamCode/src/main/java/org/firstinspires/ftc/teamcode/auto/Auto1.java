package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static org.firstinspires.ftc.teamcode.auto.JamDetector.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;

import org.firstinspires.ftc.teamcode.controllers.IntakeTransferController;
import static org.firstinspires.ftc.teamcode.Config.*;
import org.firstinspires.ftc.teamcode.controllers.OuttakeController;
import org.firstinspires.ftc.teamcode.controllers.AutoAimController;
import org.firstinspires.ftc.teamcode.controllers.LocalizationController;

import java.util.Locale;

@Autonomous(name = "Auto1", group = "Autonomous")
public class Auto1 extends LinearOpMode {
    private static final long AIM_MS = 400;
    private static final long SHOT_FINISH_MS = 250;
    private static final long FIRST_FLOWER_WEDGE_DELAY_MS = 300;
    private static final double SETTLE_DISTANCE_IN = 1.5;
    private static final long SETTLE_TIMEOUT_MS = 1500;
    private static final double REAR_SHOT_FLYWHEEL_VELOCITY = 1300;//1115
    private static final double FIRST_FLOWER_CONTACT_X = 137;
    private static final double SECOND_FLOWER_CONTACT_Y = 5.5;
    private static final double FLOWER_PRESS_POWER = 0.25;
    private static final long FLOWER_PRESS_MS = 450;
    private static final double RELOCALIZE_MAX_SPEED = 2;
    private static final double RELOCALIZE_MAX_CORRECTION_IN = 4;
    private static final double VISION_MAX_ROTATION_POWER = 0.1;
    private static final double AIM_STEADY_TURN_RATE = 0.15;
    private static final long AIM_STEADY_MS = 100;
    private static final double AIM_READJUST_DEG = 1;
    private final ElapsedTime aimSteadyTimer = new ElapsedTime();
    private boolean aimLocked = false;
    private boolean aimFrozen = false;
    private Pose aimPose = null;
    private String aimSource = "none";
    private static final long HIVE_DETECT_TIMEOUT_MS = 1000;
    private final ElapsedTime hiveTimer = new ElapsedTime();
    private boolean hiveDetected = false;
    private String hiveStatus = "not checked";
    private final ElapsedTime settleTimer = new ElapsedTime();
    private String firstFlowerRelocalize = "not run";
    private String secondFlowerRelocalize = "not run";

    private Follower follower;

    private IntakeTransferController intakeTransferController;
    private OuttakeController outtakeController;
    private AutoShooter shooter;
    private AutoAimController autoAimController;
    private Alliance.Hive currentTargetHive = null;
    private LocalizationController localizationController;
    private boolean shouldAutoAim = false;
    private boolean shouldVisionRelocalize = false;
    private String visionOffset = "no estimate yet";

    private final Alliance alliance = currentAlliance;

    private final Alliance.Hive FRONT_CELL = alliance.TOP;
    private final Alliance.Hive REAR_CELL = alliance.BOTTOM;

    private final PoseFactory poseFactory = alliance == Alliance.BLUE
            ? PoseFactory.degrees()
            : PoseFactory.degrees().mirrorX(72).mirrorY(72);

    private final Pose start = poseFactory.of(87.289, 140.3444, 89.69);
    private final Pose shootOne = poseFactory.of(87, 139, 90);
    private final Pose shootOneSegment1Target = poseFactory.of(87, 87, 0);
    private final Pose faceFlower = poseFactory.of(117, 95.1221, 1.9228);
    private final Pose faceFlowerSegment1Target = poseFactory.of(140.15, 96, 0);
    private final Pose pushFlower = poseFactory.of(137, 95, 0);
    private final Pose pushFlowerSegment1Target = poseFactory.of(140.15, 95, 0);
    private final Pose shiftFlower = poseFactory.of(137, 94, 0);
    private final Pose backOffFlower = poseFactory.of(136, 95, 0);
    private final Pose pushFlowerAgain = poseFactory.of(137, 95, 0);
    private final Pose pushFlowerAgainSegment1Target = poseFactory.of(140.15, 95, 0);
    private final Pose shootTwo = poseFactory.of(81, 8, -90);
    private final Pose shootTwoControl1 = poseFactory.of(114.9576, 28.3121, 0);
    private final Pose shootTwoSegment1Target = poseFactory.of(81, 57, 0);
    private final Pose approachFlowerPollen = poseFactory.of(95.5, 24, -85.2364);
    private final Pose approachFlowerPollenSegment1Target = poseFactory.of(96, 18, 0);
    private final Pose pickUpFlowerPollen = poseFactory.of(95.5, 5.5, -93.719);
    private final Pose pickUpFlowerPollenSegment1Target = poseFactory.of(95.37, 1, 0);
    private final Pose shiftFlowerPollen = poseFactory.of(94.5, 4.5, -90);
    private final Pose backOffFlowerPollen = poseFactory.of(95.5, 6, -90);
    private final Pose pickUpFlowerPollenAgain = poseFactory.of(95.5, 5, -93.719);
    private final Pose pickUpFlowerPollenAgainSegment1Target = poseFactory.of(95.37, 2, 0);
    private final Pose shootThree = poseFactory.of(81, 8, -86.4965);
    private final Pose shootThreeSegment1Target = poseFactory.of(78, 57, 0);
    private final Pose firstFlowerContact = poseFactory.of(FIRST_FLOWER_CONTACT_X, 95, 0);
    private final Pose secondFlowerContact = poseFactory.of(95.5, SECOND_FLOWER_CONTACT_Y, -90);
    private final Pose parkAtEnd = poseFactory.of(133.2291, 45.8434, 180);
    private final Pose parkAtEndSegment1Start = poseFactory.of(133.2291, 45.8434, 180);
    private final Pose parkAtEndSegment1End = poseFactory.of(129.4, 48.2, 180);

    public Command autoRoutine() {
        return sequential(
                instant(() -> currentTargetHive = FRONT_CELL),
                follow(follower, shootOne()),
                instant(() -> {
                    intakeTransferController.toggleForward();
                    intakeTransferController.flowerIntakeUp();
                    outtakeController.close();
                }),
                waitMs(2950),
                aimAndShoot(),
                afterFirstShot()
        );
    }

    private Command afterFirstShot() {
        return sequential(
                waitMs(400),
                parallel(
                        follow(follower, faceFlower()),
                        sequential(
                                waitMs(FIRST_FLOWER_WEDGE_DELAY_MS),
                                instant(() -> intakeTransferController.flowerIntakeDown())
                        )
                ),
                follow(follower, pushFlower()),
                follow(follower, shiftFlower()),
                follow(follower, unshiftFlower()),
                follow(follower, backOffFlower()),
                follow(follower, pushFlowerAgain()),
                pressIntoFlower(),
                instant(this::relocalizeAtFirstFlower),
                instant(() -> {
                    currentTargetHive = REAR_CELL;
                    shooter.setBaseVelocity(REAR_SHOT_FLYWHEEL_VELOCITY);
                }),
                follow(follower, shootTwo()),
                sequential(
                        waitMs(1000),
                        instant(() -> intakeTransferController.flowerIntakeUp())
                ),
                waitMs(200),
                shootOrPark(afterSecondShot(), parkAtEnd())
        );
    }

    private Command afterSecondShot() {
        return sequential(
                sequential(
                        waitMs(300),
                        instant(() -> intakeTransferController.flowerIntakeDown())
                ),
                follow(follower, approachFlowerPollen()),
                waitMs(150),
                follow(follower, pickUpFlowerPollen()),
                follow(follower, shiftFlowerPollen()),
                follow(follower, unshiftFlowerPollen()),
                follow(follower, backOffFlowerPollen()),
                follow(follower, pickUpFlowerPollenAgain()),
                pressIntoFlower(),
                instant(this::relocalizeAtSecondFlower),
                instant(() -> currentTargetHive = REAR_CELL),
                follow(follower, shootThree()),
                sequential(
                        waitMs(1000),
                        instant(() -> intakeTransferController.flowerIntakeUp())
                ),
                waitMs(200),
                shootOrPark(follow(follower, parkAtEnd()), parkAtEnd())
        );
    }

    private Command shootOrPark(Command afterShot, Path parkPath) {
        return sequential(
                instant(() -> {
                    hiveTimer.reset();
                    hiveDetected = false;
                }),
                waitUntil(() -> {
                    hiveDetected = isHiveVisible();
                    return hiveDetected || hiveTimer.milliseconds() > HIVE_DETECT_TIMEOUT_MS;
                }),
                instant(() -> hiveStatus = hiveDetected ? "detected" : "not detected, parking"),
                conditional(
                        () -> hiveDetected,
                        sequential(aimAndShoot(), afterShot),
                        sequential(
                                instant(() -> {
                                    shouldAutoAim = false;
                                    shouldVisionRelocalize = false;
                                    currentTargetHive = null;
                                    intakeTransferController.flowerIntakeUp();
                                }),
                                follow(follower, parkPath)
                        )
                )
        );
    }

    private boolean isHiveVisible() {
        return autoAimController.limelight.tagDetected
                && autoAimController.limelight.getResultStalenessMs() < RESULT_TIMEOUT_MS;
    }

    private void updateAim(Pose robot) {
        if (aimFrozen && aimLocked) return;

        if (Math.abs(follower.velocity().omega) > AIM_STEADY_TURN_RATE) aimSteadyTimer.reset();
        boolean steady = aimSteadyTimer.milliseconds() >= AIM_STEADY_MS;
        if (!steady && !aimFrozen) return;

        double target = robot.heading() + Math.toRadians(autoAimController.getHeadingError());

        if (!aimLocked) {
            lockAim(robot, target);
        } else if (autoAimController.usingLimelight) {
            double change = target - aimPose.heading();
            double changeDeg = Math.toDegrees(Math.atan2(Math.sin(change), Math.cos(change)));
            if (Math.abs(changeDeg) > AIM_READJUST_DEG) lockAim(aimPose, target);
        }
    }

    private void lockAim(Pose position, double heading) {
        aimPose = new Pose(position.x(), position.y(), Math.atan2(Math.sin(heading), Math.cos(heading)));
        aimLocked = true;
        aimSource = autoAimController.usingLimelight ? "limelight" : "odometry";
        aimSteadyTimer.reset();
        follower.hold(aimPose);
    }

    private void updateVisionRelocalize() {
        if (follower.velocity().linSpeed() >= RELOCALIZE_MAX_SPEED
                || Math.abs(autoAimController.rotation) > VISION_MAX_ROTATION_POWER) return;

        Pose before = follower.pose();
        localizationController.update();
        if (!localizationController.hasValidEstimate()) return;

        Pose vision = localizationController.getEstimatedPose();
        double headingOffset = vision.heading() - before.heading();
        visionOffset = String.format(Locale.US, "x %.2f, y %.2f, heading %.1f, tags %d",
                vision.x() - before.x(),
                vision.y() - before.y(),
                Math.toDegrees(Math.atan2(Math.sin(headingOffset), Math.cos(headingOffset))),
                localizationController.getAcceptedTags());
    }

    private Command pressIntoFlower() {
        return sequential(
                instant(() -> follower.manual(FLOWER_PRESS_POWER, 0, 0)),
                waitMs(FLOWER_PRESS_MS)
        );
    }

    private void relocalizeAtFirstFlower() {
        double correction = firstFlowerContact.x() - follower.pose().x();
        boolean accepted = canRelocalize(correction);
        if (accepted) follower.setX(firstFlowerContact.x());
        firstFlowerRelocalize = describeRelocalize(accepted, correction);
        follower.stop();
    }

    private void relocalizeAtSecondFlower() {
        double correction = secondFlowerContact.y() - follower.pose().y();
        boolean accepted = canRelocalize(correction);
        if (accepted) follower.setY(secondFlowerContact.y());
        secondFlowerRelocalize = describeRelocalize(accepted, correction);
        follower.stop();
    }

    private boolean canRelocalize(double correction) {
        return follower.velocity().linSpeed() < RELOCALIZE_MAX_SPEED
                && Math.abs(correction) <= RELOCALIZE_MAX_CORRECTION_IN;
    }

    private String describeRelocalize(boolean accepted, double correction) {
        return String.format(Locale.US, "%s %.2f in", accepted ? "applied" : "rejected", correction);
    }

    private Command aimAndShoot() {
        return sequential(
                instant(settleTimer::reset),
                waitUntil(() -> follower.distanceToEndpoint() < SETTLE_DISTANCE_IN || settleTimer.milliseconds() > SETTLE_TIMEOUT_MS),
                instant(() -> {
                    aimLocked = false;
                    aimFrozen = false;
                    aimSource = "none";
                    aimSteadyTimer.reset();
                    shouldAutoAim = true;
                    shouldVisionRelocalize = true;
                }),
                waitMs(AIM_MS),
                instant(() -> {
                    shouldVisionRelocalize = false;
                    aimFrozen = true;
                }),
                gateShots(),
                waitMs(SHOT_FINISH_MS),
                instant(() -> {
                    shouldAutoAim = false;
                    currentTargetHive = null;
                })
        );
    }

    private Command gateShots() {
        int opens = Math.max(1, AutoShooter.GATE_OPENS_PER_SHOOT);
        Command[] steps = new Command[opens * 3 + (opens - 1)];
        int i = 0;
        for (int n = 0; n < opens; n++) {
            if (n > 0) steps[i++] = waitMs(AutoShooter.SHOT_GAP_MS);
            steps[i++] = instant(shooter::openGate);
            steps[i++] = waitMs(AutoShooter.SHOT_OPEN_MS);
            steps[i++] = instant(shooter::closeGate);
        }
        return sequential(steps);
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        JamDetector.init(hardwareMap);
        intakeTransferController = new IntakeTransferController(hardwareMap);
        outtakeController = new OuttakeController(hardwareMap);
        shooter = new AutoShooter(outtakeController);
        autoAimController = new AutoAimController(hardwareMap);
        localizationController = new LocalizationController(autoAimController.limelight, follower);
        follower.setPose(start);
        follower.update();

        try {
            waitForStart();
            schedule(autoRoutine());

            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();

                Pose robot = follower.pose();
                if (currentTargetHive != null) {
                    autoAimController.update(currentTargetHive, robot);
                    if (shouldVisionRelocalize) updateVisionRelocalize();
                }
                shooter.update();
                intakeTransferController.update();

                if (shouldAutoAim && currentTargetHive != null) updateAim(robot);

                telemetry.addData("hive", hiveStatus);
                telemetry.addData("aim source", aimSource);
                telemetry.addData("aim error deg", autoAimController.getHeadingError());
                telemetry.addData("vision status", localizationController.getStatus());
                telemetry.addData("vision minus odometry", visionOffset);
                telemetry.addData("flower 1 relocalize X", firstFlowerRelocalize);
                telemetry.addData("flower 2 relocalize Y", secondFlowerRelocalize);
                JamDetector.addTelemetry(telemetry);
                telemetry.update();
            }
        } finally {
            OpModeStorage.autonomousEndPose = follower.pose();
        }
    }

    public Path shootOne() {
        return line(start, shootOne).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(shootOneSegment1Target).reverse()));
    }

    public Path faceFlower() {
        return line(shootOne, faceFlower).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(faceFlowerSegment1Target)));
    }

    public Path pushFlower() {
        return line(faceFlower, pushFlower).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(pushFlowerSegment1Target))).with(Constants.foresightConfig.maxPathSpeed.at(0.7));
    }

    public Path shiftFlower() {
        return line(pushFlower, shiftFlower).constant(shiftFlower);
    }

    public Path unshiftFlower() {
        return line(shiftFlower, pushFlower).constant(pushFlower);
    }

    public Path backOffFlower() {
        return line(pushFlower, backOffFlower).reverseTangent();
    }

    public Path pushFlowerAgain() {
        return line(backOffFlower, pushFlowerAgain).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(pushFlowerAgainSegment1Target))).with(Constants.foresightConfig.maxPathSpeed.at(0.7));
    }

    public Path shootTwo() {
        return curve(pushFlowerAgain, shootTwoControl1, shootTwo).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(shootTwoSegment1Target).reverse()));
    }

    public Path approachFlowerPollen() {
        return line(shootTwo, approachFlowerPollen).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(approachFlowerPollenSegment1Target)));
    }

    public Path pickUpFlowerPollen() {
        return line(approachFlowerPollen, pickUpFlowerPollen).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(pickUpFlowerPollenSegment1Target))).with(Constants.foresightConfig.maxPathSpeed.at(0.7));
    }

    public Path shiftFlowerPollen() {
        return line(pickUpFlowerPollen, shiftFlowerPollen).constant(shiftFlowerPollen);
    }

    public Path unshiftFlowerPollen() {
        return line(shiftFlowerPollen, pickUpFlowerPollen).constant(shiftFlowerPollen);
    }

    public Path backOffFlowerPollen() {
        return line(pickUpFlowerPollen, backOffFlowerPollen).reverseTangent();
    }

    public Path pickUpFlowerPollenAgain() {
        return line(backOffFlowerPollen, pickUpFlowerPollen).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(pickUpFlowerPollenSegment1Target))).with(Constants.foresightConfig.maxPathSpeed.at(0.7));
    }

    public Path shootThree() {
        return line(pickUpFlowerPollen, shootThree).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(shootThreeSegment1Target).reverse()));
    }

    public Path parkAtEnd() {
        return line(shootThree, parkAtEnd).heading(Interpolator.piecewise().until(1, Interpolator.linear(parkAtEndSegment1Start, parkAtEndSegment1End)));
    }
}
