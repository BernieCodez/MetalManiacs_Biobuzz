package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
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
@Autonomous(name = "Auto4", group = "Autonomous")
public class Auto4 extends LinearOpMode {

    private static final long AIM_MS = 400;
    private static final long SHOT_FINISH_MS = 250;
    private static final double SETTLE_DISTANCE_IN = 1.5;
    private static final long SETTLE_TIMEOUT_MS = 1500;
    private static final double REAR_SHOT_FLYWHEEL_VELOCITY = 1081;
    private final ElapsedTime settleTimer = new ElapsedTime();

    private static final long WAIT_BEFORE_PRELOAD_MS = 3250;
    private final long WAIT_BEFORE_WALL_FLOWER_MS = currentAlliance == Alliance.RED ? 2000 : 1750;
    private static final long WAIT_BEFORE_PARK_MS = 0;

    private Follower follower;

    private IntakeTransferController intakeTransferController;
    private OuttakeController outtakeController;
    private AutoShooter shooter;
    private AutoAimController autoAimController;
    private Alliance.Hive currentTargetHive = null;
    private boolean shouldAutoAim = false;

    private final Alliance alliance = currentAlliance;

    private final Alliance.Hive FRONT_CELL = alliance.TOP;
    private final Alliance.Hive REAR_CELL = alliance.BOTTOM;

    private final PoseFactory poseFactory = alliance == Alliance.BLUE
            ? PoseFactory.degrees()
            : PoseFactory.degrees().mirrorX(72).mirrorY(72);

    private final Pose start = poseFactory.of(85.3292, 5.1915, 90);
    private final Pose waitThenShootPreloadsBackCell = poseFactory.of(80, 9.9471, -90);
    private final Pose waitThenShootPreloadsBackCellSegment1Target = poseFactory.of(84, 57, 0);
    private final Pose waitForUsThenWallFlower = poseFactory.of(114, 95.1221, 1.9228);
    private final Pose waitForUsThenWallFlowerControl1 = poseFactory.of(141.5, 18.5227, 0);
    private final Pose waitForUsThenWallFlowerSegment1Target = poseFactory.of(140.15, 96, 0);
    private final Pose pushFlower = poseFactory.of(134, 95, 6.9952);
    private final Pose backOffFlower = poseFactory.of(123.988, 95.0042, 0);
    private final Pose pushFlowerAgain = poseFactory.of(130.0976, 94.6899, 0);
    private final Pose pushFlowerSegment1Target = poseFactory.of(140.15, 96, 0);
    private final Pose shootFrontCell = poseFactory.of(87, 139, 90);
    private final Pose shootFrontCellSegment1Target = poseFactory.of(87, 87, 0);
    private final Pose waitForUsThenPark = poseFactory.of(133.6, 26, -86.3588);
    private final Pose waitForUsThenParkControl1 = poseFactory.of(141.5, 141.5, 0);
    private final Pose waitForUsThenParkControl2 = poseFactory.of(129.6838, 84.2613, 0);
    private final Pose waitForUsThenParkSegment1Target = poseFactory.of(135, 4, 0);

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
                waitMs(WAIT_BEFORE_WALL_FLOWER_MS),
                instant(() -> intakeTransferController.flowerIntakeDown()),
                follow(follower, waitForUsThenWallFlower()),
                waitMs(200),
                follow(follower, pushFlower()),
                waitMs(1500),
                follow(follower, backOffFlower()),
                follow(follower, pushFlowerAgain()),
                instant(() -> {
                    currentTargetHive = FRONT_CELL;
                    shooter.clearBaseVelocity();
                }),
                follow(follower, shootFrontCell()),
                sequential(
                        waitMs(800),
                        instant(() -> intakeTransferController.flowerIntakeUp())
                ),
                waitMs(250),
                aimAndShoot(),
                waitMs(WAIT_BEFORE_PARK_MS),
                follow(follower, waitForUsThenPark())
        );
    }

    private Command aimAndShoot() {
        return sequential(
                instant(settleTimer::reset),
                waitUntil(() -> follower.distanceToEndpoint() < SETTLE_DISTANCE_IN || settleTimer.milliseconds() > SETTLE_TIMEOUT_MS),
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
        intakeTransferController = new IntakeTransferController(hardwareMap);
        outtakeController = new OuttakeController(hardwareMap);
        shooter = new AutoShooter(outtakeController);
        autoAimController = new AutoAimController(hardwareMap);
        follower.setPose(start);
        follower.update();

        ElapsedTime autoTimer = new ElapsedTime();

        try {
            waitForStart();
            autoTimer.reset();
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
                    ManualDrive.driveOrHold(follower, new DrivePowers(0, 0, autoAimController.rotation));
                }

                telemetry.addData("auto time", autoTimer.seconds());
                telemetry.addData("auto aim rotation", autoAimController.rotation);
                telemetry.addData("x", robot.x());
                telemetry.addData("y", robot.y());
                telemetry.addData("heading", robot.heading());

                if (follower.currentPath() != null) {
                    telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                    telemetry.addData("Path number", follower.pathIndex());
                }

                telemetry.update();
            }

        } finally {
            OpModeStorage.autonomousEndPose = follower.pose();
        }
    }

    public Path waitThenShootPreloadsBackCell() {
        return line(start, waitThenShootPreloadsBackCell).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(waitThenShootPreloadsBackCellSegment1Target).reverse()));
    }

    public Path waitForUsThenWallFlower() {
        return curve(waitThenShootPreloadsBackCell, waitForUsThenWallFlowerControl1, waitForUsThenWallFlower).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(waitForUsThenWallFlowerSegment1Target)));
    }

    public Path pushFlower() {
        return line(waitForUsThenWallFlower, pushFlower).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(pushFlowerSegment1Target))).with(Constants.foresightConfig.maxPathSpeed.at(0.7));
    }

    public Path backOffFlower() {
        return line(pushFlower, backOffFlower).reverseTangent();
    }

    public Path pushFlowerAgain() {
        return line(backOffFlower, pushFlowerAgain).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(pushFlowerSegment1Target))).with(Constants.foresightConfig.maxPathSpeed.at(0.7));
    }

    public Path shootFrontCell() {
        return line(pushFlowerAgain, shootFrontCell).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(shootFrontCellSegment1Target).reverse()));
    }

    public Path waitForUsThenPark() {
        return curve(shootFrontCell, waitForUsThenParkControl1, waitForUsThenParkControl2, waitForUsThenPark).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(waitForUsThenParkSegment1Target)));
    }
}
