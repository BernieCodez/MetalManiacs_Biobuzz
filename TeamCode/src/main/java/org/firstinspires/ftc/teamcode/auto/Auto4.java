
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

@Autonomous(name = "Auto4", group = "Autonomous")
public class Auto4 extends LinearOpMode {

    private static final long AIM_MS = 400;
    private static final long SHOT_FINISH_MS = 250;
    private static final double SETTLE_DISTANCE_IN = 1.5;
    private static final long SETTLE_TIMEOUT_MS = 1500;

    private static final double REAR_SHOT_FLYWHEEL_VELOCITY = 1081;

    private final ElapsedTime settleTimer = new ElapsedTime();

    private static final long WAIT_BEFORE_PRELOAD_MS = 5000;
    private static final long WAIT_BEFORE_PARK_MS = 0;

    private Follower follower;

    private IntakeTransferController intakeTransferController;
    private OuttakeController outtakeController;
    private AutoShooter shooter;
    private AutoAimController autoAimController;

    private BallCounter ballCounter;

    private Alliance.Hive currentTargetHive = null;
    private boolean shouldAutoAim = false;

    private final Alliance alliance = currentAlliance;

    private final Alliance.Hive REAR_CELL = alliance.BOTTOM;

    private final PoseFactory poseFactory = alliance == Alliance.BLUE
            ? PoseFactory.degrees()
            : PoseFactory.degrees().mirrorX(72).mirrorY(72);

    private final Pose start = poseFactory.of(85.3292, 5.1915, 90);
    private final Pose waitThenShootPreloadsBackCell = poseFactory.of(80, 9.9471, -90);
    private final Pose waitThenShootPreloadsBackCellSegment1Target = poseFactory.of(84, 57, 0);
    private final Pose approachFlowerPollen = poseFactory.of(95.5, 24, -85.2364);
    private final Pose approachFlowerPollenSegment1Target = poseFactory.of(96, 18, 0);
    private final Pose pickUpFlowerPollen = poseFactory.of(95.5, 3.5, -93.719);
    private final Pose pickUpFlowerPollenSegment1Target = poseFactory.of(95.37, 1, 0);
    private final Pose shiftFlowerPollen = poseFactory.of(94.5, 3.5, -90);
    private final Pose backOffFlowerPollen = poseFactory.of(95.5, 5, -90);
    private final Pose shootBackCell = poseFactory.of(80, 9.9471, -90);
    private final Pose shootBackCellControl1 = poseFactory.of(90.5256, 14.8378, 0);
    private final Pose shootBackCellSegment1Target = poseFactory.of(84, 57, 0);
    private final Pose waitForUsThenPark = poseFactory.of(133.6, 26, 180);
    private final Pose waitForUsThenParkSegment1Heading = poseFactory.of(133.6, 26, 180);

    public Command autoRoutine() {
        return sequential(
                instant(() -> {
                    intakeTransferController.toggleForward();
                    intakeTransferController.flowerIntakeUp();
                    outtakeController.close();
                }),

                waitMs(WAIT_BEFORE_PRELOAD_MS),

                instant(() -> {
                    currentTargetHive = REAR_CELL;
                    shooter.setBaseVelocity(REAR_SHOT_FLYWHEEL_VELOCITY);
                }),

                follow(follower, waitThenShootPreloadsBackCell()),
                waitMs(1100),
                aimAndShoot(),

                waitMs(300),
                instant(() -> intakeTransferController.flowerIntakeDown()),

                follow(follower, approachFlowerPollen()),
                waitMs(150),
                follow(follower, pickUpFlowerPollen()),
                follow(follower, shiftFlowerPollen()),
                follow(follower, unshiftFlowerPollen()),
                follow(follower, backOffFlowerPollen()),
                follow(follower, pickUpFlowerPollenAgain()),

                waitMs(450),

                instant(() -> currentTargetHive = REAR_CELL),
                follow(follower, shootBackCell()),
                waitMs(1000),

                instant(() -> intakeTransferController.flowerIntakeUp()),
                waitMs(200),
                aimAndShoot(),

                waitMs(WAIT_BEFORE_PARK_MS),
                follow(follower, waitForUsThenPark())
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

        // Create one shared ball counter.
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

                // Update intake and enforce the 4-ball limit.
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

    public Path waitThenShootPreloadsBackCell() {
        return line(start, waitThenShootPreloadsBackCell)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.facingPoint(
                                waitThenShootPreloadsBackCellSegment1Target
                        ).reverse()));
    }

    public Path approachFlowerPollen() {
        return line(waitThenShootPreloadsBackCell, approachFlowerPollen)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.facingPoint(
                                approachFlowerPollenSegment1Target
                        )));
    }

    public Path pickUpFlowerPollen() {
        return line(approachFlowerPollen, pickUpFlowerPollen)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.facingPoint(
                                pickUpFlowerPollenSegment1Target
                        )))
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7));
    }

    public Path shiftFlowerPollen() {
        return line(pickUpFlowerPollen, shiftFlowerPollen)
                .constant(shiftFlowerPollen);
    }

    public Path unshiftFlowerPollen() {
        return line(shiftFlowerPollen, pickUpFlowerPollen)
                .constant(shiftFlowerPollen);
    }

    public Path backOffFlowerPollen() {
        return line(pickUpFlowerPollen, backOffFlowerPollen)
                .reverseTangent();
    }

    public Path pickUpFlowerPollenAgain() {
        return line(backOffFlowerPollen, pickUpFlowerPollen)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.facingPoint(
                                pickUpFlowerPollenSegment1Target
                        )))
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7));
    }

    public Path shootBackCell() {
        return curve(pickUpFlowerPollen, shootBackCellControl1, shootBackCell)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.facingPoint(
                                shootBackCellSegment1Target
                        ).reverse()));
    }

    public Path waitForUsThenPark() {
        return line(shootBackCell, waitForUsThenPark)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.constant(
                                waitForUsThenParkSegment1Heading
                        )));
    }
}
