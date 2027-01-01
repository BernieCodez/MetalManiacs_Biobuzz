package org.firstinspires.ftc.teamcode.auto.testautos;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static org.firstinspires.ftc.teamcode.auto.JamDetector.follow;

import org.firstinspires.ftc.teamcode.auto.JamDetector;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.controllers.IntakeTransferController;
import org.firstinspires.ftc.teamcode.controllers.OuttakeController;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Flower Wedge Auto Test", group = "Autonomous")
public class FlowerWedgeAutoTest extends LinearOpMode {
    private static final double START_X = 110.5;
    private static final double FLOWER_X = 133.10;
    private static final double WIGGLE_IN_X = 137;
    private static final double FLOWER_CONTACT_X = 137;
    private static final double ROBOT_Y = 98.5;
    private static final long WEDGE_DOWN_MS = 800;
    private static final double FLOWER_PRESS_POWER = 0.25;
    private static final long FLOWER_PRESS_MS = 450;
    private static final long FLOWER_WAIT_MS = 2000;
    private static final double WIGGLE_DISTANCE_IN = 3.6;
    private static final long AFTER_WIGGLE_WAIT_MS = 1000;
    private static final long INTAKE_OFF_DELAY_MS = 1000;
    private static final double RELOCALIZE_MAX_SPEED = 2;
    private static final double RELOCALIZE_MAX_CORRECTION_IN = 4;

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(START_X, ROBOT_Y, 0);
    private final Pose pushFlower = poseFactory.of(FLOWER_X, ROBOT_Y, 0);
    private final Pose wiggleIn = poseFactory.of(WIGGLE_IN_X, ROBOT_Y, 0);
    private final Pose wiggleBack = poseFactory.of(FLOWER_X - WIGGLE_DISTANCE_IN, ROBOT_Y, 0);

    private Follower follower;
    private IntakeTransferController intakeTransferController;
    private double positionFix = 0;
    private String step = "ready";

    public Command autoRoutine() {
        return sequential(
                instant(() -> {
                    step = "wedge going down";
                    intakeTransferController.toggleForward();
                    intakeTransferController.lockFlowerIntakeDown();
                    intakeTransferController.setFlowerIntakePressing(true);
                }),
                waitMs(WEDGE_DOWN_MS),
                instant(() -> step = "driving to flower"),
                follow(follower, driveToFlower()),
                instant(() -> {
                    step = "pressing into flower";
                    follower.manual(FLOWER_PRESS_POWER, 0, 0);
                }),
                waitMs(FLOWER_PRESS_MS),
                instant(() -> {
                    relocalizeAtFlower();
                    step = "waiting in flower";
                }),
                waitMs(FLOWER_WAIT_MS - FLOWER_PRESS_MS),
                instant(() -> step = "wiggle"),
                follow(follower, moveStraight(pushFlower, wiggleBack)),
                follow(follower, moveStraight(wiggleBack, wiggleIn)),
                instant(() -> step = "waiting after wiggle"),
                waitMs(AFTER_WIGGLE_WAIT_MS),
                instant(() -> {
                    step = "backing out";
                    follower.setX(follower.pose().x() - positionFix);
                }),
                follow(follower, moveStraight(wiggleIn, start)),
                instant(() -> intakeTransferController.setFlowerIntakePressing(false)),
                waitMs(INTAKE_OFF_DELAY_MS),
                instant(() -> {
                    intakeTransferController.stop();
                    step = "done";
                })
        );
    }

    private void relocalizeAtFlower() {
        double correction = FLOWER_CONTACT_X - follower.pose().x();
        boolean accepted = follower.velocity().linSpeed() < RELOCALIZE_MAX_SPEED
                && Math.abs(correction) <= RELOCALIZE_MAX_CORRECTION_IN;
        if (accepted) {
            follower.setX(FLOWER_CONTACT_X);
            positionFix = correction;
        }
        follower.stop();
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        JamDetector.init(hardwareMap);
        intakeTransferController = new IntakeTransferController(hardwareMap);
        OuttakeController outtakeController = new OuttakeController(hardwareMap);
        follower.setPose(start);
        follower.update();

        intakeTransferController.flowerIntakeUp();
        intakeTransferController.update();
        outtakeController.close();

        telemetry.addLine("Front of robot on the first mat line, facing the flower.");
        telemetry.addLine("Place it 2.5 inches left of the flower's center, same as TwoTipSoloAuto.");
        telemetry.addLine("The wedge should be up now.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            intakeTransferController.update();

            telemetry.addData("step", step);
            telemetry.addData("robot x", follower.pose().x());
            telemetry.addData("robot y", follower.pose().y());
            telemetry.addData("robot heading deg", Math.toDegrees(follower.pose().heading()));
            JamDetector.addTelemetry(telemetry);
            telemetry.update();
        }
    }

    public Path driveToFlower() {
        return line(start, pushFlower).constant(pushFlower).with(Constants.foresightConfig.maxPathSpeed.at(0.85));
    }

    public Path moveStraight(Pose from, Pose to) {
        return line(from, to).constant(pushFlower);
    }
}
