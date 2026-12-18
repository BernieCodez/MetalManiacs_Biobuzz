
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

@Autonomous(name = "Auto5", group = "Autonomous")
public class Auto5 extends LinearOpMode {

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
    private final Alliance.Hive REAR_CELL = alliance.BOTTOM;

    private final PoseFactory poseFactory = alliance == Alliance.BLUE
            ? PoseFactory.degrees()
            : PoseFactory.degrees().mirrorX(72).mirrorY(72);

    private final Pose start = poseFactory.of(87.289, 140.3444, 89.69);
    private final Pose shootOne = poseFactory.of(87, 139, 90);
    private final Pose shootOneSegment1Target = poseFactory.of(87, 87, 0);
    private final Pose parkAtEnd = poseFactory.of(133.2291, 45.8434, 180);
    private final Pose parkAtEndControl1 = poseFactory.of(121.3313, 93.4981, 0);
    private final Pose parkAtEndSegment1Start = poseFactory.of(133.2291, 45.8434, 180);
    private final Pose parkAtEndSegment1End = poseFactory.of(133.2291, 45.8434, 180);

    public Command autoRoutine() {
        return sequential(
                instant(() -> {
                    intakeTransferController.toggleForward();
                    intakeTransferController.flowerIntakeUp();
                    outtakeController.close();
                }),

                instant(() -> currentTargetHive = FRONT_CELL),

                waitMs(5000),

                follow(follower, shootOne()),

                waitMs(1100),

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

    public Path shootOne() {
        return line(start, shootOne)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.facingPoint(
                                shootOneSegment1Target
                        ).reverse()));
    }

    public Path parkAtEnd() {
        return curve(shootOne, parkAtEndControl1, parkAtEnd)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.linear(
                                parkAtEndSegment1Start,
                                parkAtEndSegment1End
                        )));
    }
}
