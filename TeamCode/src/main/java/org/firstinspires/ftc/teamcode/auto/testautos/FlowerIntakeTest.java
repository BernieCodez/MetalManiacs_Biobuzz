package org.firstinspires.ftc.teamcode.auto.testautos;

import static com.pedropathing.api.Paths.*;

import org.firstinspires.ftc.teamcode.auto.JamDetector;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static org.firstinspires.ftc.teamcode.auto.JamDetector.follow;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.controllers.IntakeTransferController;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import static org.firstinspires.ftc.teamcode.Config.*;

@Autonomous(name = "FlowerIntakeTest", group = "Autonomous")
public class FlowerIntakeTest extends LinearOpMode {
    private Follower follower;
    private IntakeTransferController intakeTransferController;

    private final Alliance alliance = currentAlliance;

    private final PoseFactory poseFactory = alliance == Alliance.BLUE
            ? PoseFactory.degrees()
            : PoseFactory.degrees().mirrorX(72).mirrorY(72);

    private static final double FLOWER_SPEED = 0.35;
    private static final long SMALL_MOVE_TIMEOUT_MS = 1500;
    private static final long INTAKE_OFF_DELAY_MS = 3000;

    private final Pose start = poseFactory.of(117, 95, 0);
    private final Pose pushFlower = poseFactory.of(135, 95, 0);
    private final Pose pushFlowerTarget = poseFactory.of(140.15, 95, 0);
    private final Pose shiftFlower = poseFactory.of(135, 94, 0);
    private final Pose backOffFlower = poseFactory.of(134, 95, 0);

    public Command autoRoutine() {
        return sequential(
                instant(() -> {
                    intakeTransferController.toggleForward();
                    intakeTransferController.flowerIntakeDown();
                }),
                follow(follower, pushFlower()),
                smallMove(shiftFlower()),
                smallMove(unshiftFlower()),
                smallMove(backOffFlower()),
                smallMove(pushFlowerAgain()),
                waitMs(450),
                follow(follower, driveBack()),
                waitMs(1000),
                instant(() -> intakeTransferController.flowerIntakeUp()),
                waitMs(INTAKE_OFF_DELAY_MS),
                instant(() -> intakeTransferController.stop())
        );
    }

    private Command smallMove(Path path) {
        return race(PedroCommands.follow(follower, path), waitMs(SMALL_MOVE_TIMEOUT_MS));
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        JamDetector.init(hardwareMap);
        intakeTransferController = new IntakeTransferController(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            intakeTransferController.update();

            JamDetector.addTelemetry(telemetry);
            telemetry.update();
        }
    }

    public Path pushFlower() {
        return line(start, pushFlower).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(pushFlowerTarget))).with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_SPEED));
    }

    public Path shiftFlower() {
        return line(pushFlower, shiftFlower).constant(shiftFlower).with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_SPEED));
    }

    public Path unshiftFlower() {
        return line(shiftFlower, pushFlower).constant(pushFlower).with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_SPEED));
    }

    public Path backOffFlower() {
        return line(pushFlower, backOffFlower).reverseTangent().with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_SPEED));
    }

    public Path pushFlowerAgain() {
        return line(backOffFlower, pushFlower).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(pushFlowerTarget))).with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_SPEED));
    }

    public Path driveBack() {
        return line(pushFlower, start).constant(start);
    }
}
