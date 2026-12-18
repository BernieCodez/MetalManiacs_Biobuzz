
package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.Config.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.interpolator.Interpolator;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.controllers.IntakeTransferController;
import org.firstinspires.ftc.teamcode.controllers.OuttakeController;
import org.firstinspires.ftc.teamcode.controllers.AutoAimController;
import org.firstinspires.ftc.teamcode.teleop.BallCounter;

@Autonomous(name = "Auto3", group = "Autonomous")
public class Auto3 extends LinearOpMode {

    private static final long AIM_MS = 400;
    private static final long SHOT_FINISH_MS = 250;
    private static final double SETTLE_DISTANCE_IN = 1.5;
    private static final long SETTLE_TIMEOUT_MS = 1500;

    private final ElapsedTime settleTimer = new ElapsedTime();

    private Follower follower;

    private IntakeTransferController intakeTransferController;
    private OuttakeController outtakeController;
    private AutoShooter shooter;
    private AutoAimController autoAimController;

    private BallCounter ballCounter;

    private Alliance.Hive currentTargetHive = null;
    private boolean shouldAutoAim = false;

    private final Alliance alliance = currentAlliance;

    private final Alliance.Hive FRONT_CELL = alliance.TOP;

    private final PoseFactory poseFactory = alliance == Alliance.BLUE
            ? PoseFactory.degrees()
            : PoseFactory.degrees().mirrorX(72).mirrorY(72);

    private final Pose start = poseFactory.of(87.289, 140.3444, 89.69);
    private final Pose shootOne = poseFactory.of(87, 139, 90);
    private final Pose shootOneSegment1Target = poseFactory.of(87, 87, 0);
    private final Pose faceGarden = poseFactory.of(141, 128, 90);
    private final Pose pickUpGarden = poseFactory.of(141, 136, 90);
    private final Pose faceFlower = poseFactory.of(117, 95.1221, 1.9228);
    private final Pose faceFlowerSegment1Target = poseFactory.of(140.15, 96, 0);
    private final Pose pushFlower = poseFactory.of(134.5, 95, 0);
    private final Pose pushFlowerSegment1Target = poseFactory.of(140.15, 95, 0);
    private final Pose shiftFlower = poseFactory.of(134.5, 94, 0);
    private final Pose backOffFlower = poseFactory.of(133, 95, 0);
    private final Pose pushFlowerAgain = poseFactory.of(134.5, 95, 0);
    private final Pose pushFlowerAgainSegment1Target = poseFactory.of(140.15, 95, 0);
    private final Pose shootThree = poseFactory.of(87, 139, 90);
    private final Pose shootThreeSegment1Target = poseFactory.of(87, 87, 0);
    private final Pose parkAtEnd = poseFactory.of(134.7127, 64.3886, 180);
    private final Pose parkAtEndSegment1Start = poseFactory.of(134.7127, 64.3886, 90);
    private final Pose parkAtEndSegment1End = poseFactory.of(134.7127, 64.3886, 180);
    private final Pose parkAtEnd2Start = poseFactory.of(134.7127, 64.3886, 180);
    private final Pose parkAtEnd2 = poseFactory.of(130.8233, 45.6789, 180);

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
                waitMs(400),
                instant(() -> intakeTransferController.flowerIntakeDown()),
                follow(follower, faceGarden()),
                follow(follower, pickUpGarden()),
                follow(follower, backupGarden()),
                waitMs(250),
                follow(follower, pickUpAgainGarden()),
                waitMs(350),
                instant(() -> currentTargetHive = FRONT_CELL),
                instant(() -> intakeTransferController.flowerIntakeUp()),
                follow(follower, shootTwo()),
                waitMs(1100),
                instant(() -> intakeTransferController.flowerIntakeUp()),
                waitMs(150),
                aimAndShoot(),
                waitMs(200),
                instant(() -> intakeTransferController.flowerIntakeDown()),
                follow(follower, faceFlower()),
                follow(follower, pushFlower()),
                follow(follower, shiftFlower()),
                follow(follower, unshiftFlower()),
                follow(follower, backOffFlower()),
                follow(follower, pushFlowerAgain()),
                waitMs(200),
                instant(() -> currentTargetHive = FRONT_CELL),
                follow(follower, shootThree()),
                waitMs(1100),
                instant(() -> intakeTransferController.flowerIntakeUp()),
                waitMs(200),
                aimAndShoot(),
                follow(follower, parkAtEnd()),
                follow(follower, parkAtEnd2())
        );
    }

    private Command aimAndShoot() {
        return sequential(
                instant(settleTimer::reset),
                waitUntil(() ->
                        follower.distanceToEndpoint() < SETTLE_DISTANCE_IN
                                || settleTimer.milliseconds() > SETTLE_TIMEOUT_MS
                ),
                instant(() -> shouldAutoAim = true),
                waitMs(AIM_MS),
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

        // Each shot: open gate, wait, close gate, record shot.
        Command[] steps = new Command[opens * 4 + (opens - 1)];

        int i = 0;

        for (int n = 0; n < opens; n++) {
            if (n > 0) {
                steps[i++] = waitMs(AutoShooter.SHOT_GAP_MS);
            }

            steps[i++] = instant(shooter::openGate);
            steps[i++] = waitMs(AutoShooter.SHOT_OPEN_MS);
            steps[i++] = instant(shooter::closeGate);
            steps[i++] = instant(ballCounter::recordShot);
        }

        return sequential(steps);
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        BallCounter ballCounter = new BallCounter(hardwareMap);
        intakeTransferController =
                new IntakeTransferController(hardwareMap, ballCounter);

        outtakeController =
                new OuttakeController(hardwareMap, ballCounter);

        shooter = new AutoShooter(outtakeController);
        autoAimController = new AutoAimController(hardwareMap);

        follower.setPose(start);
        follower.update();

        try {
            waitForStart();

            if (isStopRequested()) {
                return;
            }

            schedule(autoRoutine());

            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();

                Pose robot = follower.pose();

                if (currentTargetHive != null) {
                    autoAimController.update(currentTargetHive, robot);
                }

                shooter.update();
                intakeTransferController.update();

                if (shouldAutoAim) {
                    ManualDrive.driveOrHold(
                            follower,
                            new DrivePowers(0, 0, autoAimController.rotation)
                    );
                }

                telemetry.addData("Balls Stored", ballCounter.ballCount);
                telemetry.addData("Intake Full", ballCounter.isFull());
                telemetry.update();
            }

        } finally {
            if (intakeTransferController != null) {
                intakeTransferController.stop();
            }

            if (follower != null) {
                OpModeStorage.autonomousEndPose = follower.pose();
            }
        }
    }

    public Path shootOne() {
        return line(start, shootOne)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.facingPoint(shootOneSegment1Target).reverse()));
    }

    public Path faceGarden() {
        return line(shootOne, faceGarden).constant(faceGarden);
    }

    public Path pickUpGarden() {
        return line(faceGarden, pickUpGarden).constant(pickUpGarden);
    }

    public Path backupGarden() {
        return line(pickUpGarden, faceGarden).constant(pickUpGarden);
    }

    public Path pickUpAgainGarden() {
        return line(faceGarden, pickUpGarden).constant(pickUpGarden);
    }

    public Path shootTwo() {
        return line(pickUpGarden, shootOne)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.facingPoint(shootOneSegment1Target).reverse()));
    }

    public Path faceFlower() {
        return line(shootOne, faceFlower)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.facingPoint(faceFlowerSegment1Target)));
    }

    public Path pushFlower() {
        return line(faceFlower, pushFlower)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.facingPoint(pushFlowerSegment1Target)))
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7));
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
        return line(backOffFlower, pushFlowerAgain)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.facingPoint(pushFlowerAgainSegment1Target)))
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7));
    }

    public Path shootThree() {
        return line(pushFlowerAgain, shootThree)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.facingPoint(shootThreeSegment1Target).reverse()));
    }

    public Path parkAtEnd() {
        return line(shootThree, parkAtEnd)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.linear(
                                parkAtEndSegment1Start,
                                parkAtEndSegment1End
                        )));
    }

    public Path parkAtEnd2() {
        return line(parkAtEnd2Start, parkAtEnd2)
                .linear(parkAtEnd2Start, parkAtEnd2);
    }
}
