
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

@Autonomous(name = "Auto1", group = "Autonomous")
public class Auto1 extends LinearOpMode {

    private static final long FLOWER_TIMEOUT_MS = 4000;

    private static final long AIM_MS = 400;
    private static final long SHOT_FINISH_MS = 250;
    private static final double SETTLE_DISTANCE_IN = 1.5;
    private static final long SETTLE_TIMEOUT_MS = 1500;
    private static final double REAR_SHOT_FLYWHEEL_VELOCITY = 1115;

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
    private final Alliance.Hive REAR_CELL = alliance.BOTTOM;

    private final PoseFactory poseFactory = alliance == Alliance.BLUE
            ? PoseFactory.degrees()
            : PoseFactory.degrees().mirrorX(72).mirrorY(72);

    private final Pose start = poseFactory.of(87.289, 140.3444, 89.69);
    private final Pose shootOne = poseFactory.of(87, 139, 90);
    private final Pose shootOneSegment1Target = poseFactory.of(87, 87, 0);
    private final Pose faceFlower = poseFactory.of(117, 95.1221, 1.9228);
    private final Pose faceFlowerSegment1Target = poseFactory.of(140.15, 96, 0);
    private final Pose pushFlower = poseFactory.of(133.5, 95, 0);
    private final Pose pushFlowerSegment1Target = poseFactory.of(140.15, 95, 0);
    private final Pose shiftFlower = poseFactory.of(133.5, 94, 0);
    private final Pose backOffFlower = poseFactory.of(132.5, 95, 0);
    private final Pose pushFlowerAgain = poseFactory.of(133.5, 95, 0);
    private final Pose pushFlowerAgainSegment1Target = poseFactory.of(140.15, 95, 0);
    private final Pose shootTwo = poseFactory.of(81, 8, -90);
    private final Pose shootTwoControl1 = poseFactory.of(114.9576, 28.3121, 0);
    private final Pose shootTwoSegment1Target = poseFactory.of(81, 57, 0);
    private final Pose approachFlowerPollen = poseFactory.of(95.5, 24, -85.2364);
    private final Pose approachFlowerPollenSegment1Target = poseFactory.of(96, 18, 0);
    private final Pose pickUpFlowerPollen = poseFactory.of(95.5, 6.5, -93.719);
    private final Pose pickUpFlowerPollenSegment1Target = poseFactory.of(95.37, 1, 0);
    private final Pose shiftFlowerPollen = poseFactory.of(94.5, 6.5, -90);
    private final Pose backOffFlowerPollen = poseFactory.of(95.5, 7, -90);
    private final Pose pickUpFlowerPollenAgain = poseFactory.of(95.5, 6, -93.719);
    private final Pose pickUpFlowerPollenAgainSegment1Target = poseFactory.of(95.37, 2, 0);
    private final Pose shootThree = poseFactory.of(81, 8, -86.4965);
    private final Pose shootThreeSegment1Target = poseFactory.of(78, 57, 0);
    private final Pose parkAtEnd = poseFactory.of(133.2291, 45.8434, 180);
    private final Pose parkAtEndSegment1Start = poseFactory.of(133.2291, 45.8434, 180);
    private final Pose parkAtEndSegment1End = poseFactory.of(133.2291, 45.8434, 180);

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
                sequential(
                        waitMs(400),
                        instant(() -> intakeTransferController.flowerIntakeDown())
                ),
                flowerCollection(sequential(
                        follow(follower, faceFlower()),
                        follow(follower, pushFlower()),
                        follow(follower, shiftFlower()),
                        follow(follower, unshiftFlower()),
                        follow(follower, backOffFlower()),
                        follow(follower, pushFlowerAgain())
                )),
                waitMs(450),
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
                aimAndShoot(),
                sequential(
                        waitMs(300),
                        instant(() -> intakeTransferController.flowerIntakeDown())
                ),
                flowerCollection(sequential(
                        follow(follower, approachFlowerPollen()),
                        waitMs(150),
                        follow(follower, pickUpFlowerPollen()),
                        follow(follower, shiftFlowerPollen()),
                        follow(follower, unshiftFlowerPollen()),
                        follow(follower, backOffFlowerPollen()),
                        follow(follower, pickUpFlowerPollenAgain())
                )),
                waitMs(450),
                instant(() -> currentTargetHive = REAR_CELL),
                follow(follower, shootThree()),
                sequential(
                        waitMs(1000),
                        instant(() -> intakeTransferController.flowerIntakeUp())
                ),
                waitMs(200),
                aimAndShoot(),
                follow(follower, parkAtEnd())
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

    public Path shootTwo() {
        return curve(pushFlowerAgain, shootTwoControl1, shootTwo)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.facingPoint(shootTwoSegment1Target).reverse()));
    }

    public Path approachFlowerPollen() {
        return line(shootTwo, approachFlowerPollen)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.facingPoint(approachFlowerPollenSegment1Target)));
    }

    public Path pickUpFlowerPollen() {
        return line(approachFlowerPollen, pickUpFlowerPollen)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.facingPoint(pickUpFlowerPollenSegment1Target)))
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7));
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
        return line(backOffFlowerPollen, pickUpFlowerPollen)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.facingPoint(pickUpFlowerPollenSegment1Target)))
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7));
    }

    public Path shootThree() {
        return line(pickUpFlowerPollen, shootThree)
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

    private Command flowerCollection(Command collection) {
        ElapsedTime timer = new ElapsedTime();

        return sequential(
                instant(timer::reset),
                race(
                        collection,
                        waitUntil(() ->
                                timer.milliseconds() >= FLOWER_TIMEOUT_MS
                        )
                ),
                instant(() -> {
                    if (timer.milliseconds() >= FLOWER_TIMEOUT_MS) {
                        follower.stop();
                    }
                })
        );
    }
}
