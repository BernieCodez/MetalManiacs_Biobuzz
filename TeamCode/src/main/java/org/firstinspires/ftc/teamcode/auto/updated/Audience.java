package org.firstinspires.ftc.teamcode.auto.updated;

import static com.pedropathing.api.Paths.*;

import com.bylazar.telemetry.Plugin;
import com.bylazar.telemetry.TelemetryManager;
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

import org.firstinspires.ftc.teamcode.auto.AutoShooter;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;

import org.firstinspires.ftc.teamcode.controllers.IntakeTransferController;
import static org.firstinspires.ftc.teamcode.Config.*;
import org.firstinspires.ftc.teamcode.controllers.OuttakeController;
import org.firstinspires.ftc.teamcode.controllers.AutoAimController;

@Autonomous(name = "Audience (Shoot Second) v1", group = "Autonomous") //BOTTOM BTW SHOOT NON NECTAR SIDE
public class Audience extends LinearOpMode {

    private static final long AIM_MS = 400;
    private static final long SHOT_FINISH_MS = 250;
    private static final double SETTLE_DISTANCE_IN = 1.5;
    private static final long SETTLE_TIMEOUT_MS = 1500;
    private static final long TAG_TIMEOUT_MS = 2500;
    private final ElapsedTime tagTimer = new ElapsedTime();
    private boolean tagFound = false;

    private static final double REAR_SHOT_FLYWHEEL_VELOCITY = 1150;
    private final ElapsedTime settleTimer = new ElapsedTime();

    private Follower follower;

    private IntakeTransferController intakeTransfer;
    private OuttakeController outtake;
    private AutoShooter shooter;
    private final TelemetryManager panels = Plugin.INSTANCE.getManager();
    private AutoAimController autoAimController;
    private Alliance.Hive currentTargetHive = null;
    private boolean shouldAutoAim = false;

    private final Alliance alliance = currentAlliance;

    private final Alliance.Hive FRONT_CELL = alliance.TOP;
    private final Alliance.Hive REAR_CELL = alliance.BOTTOM;

    private final PoseFactory poseFactory = alliance == Alliance.BLUE
            ? PoseFactory.degrees()
            : PoseFactory.degrees().mirrorX(72).mirrorY(72);

    private final Pose start = poseFactory.of(82, 8, 270);
    private final Pose toShootingPosition = poseFactory.of(95, 13, -79.6952);
    private final Pose toShootingPositionControl1 = poseFactory.of(90, 24, 0);
    private final Pose toShootingPositionSegment1Heading = poseFactory.of(95, 13, 270);
    private final Pose toShootingPositionSegment2Target = poseFactory.of(87, 57, 0);
    private final Pose intakeFlower = poseFactory.of(95, 0.5, 270);
    private final Pose backUpFlower = poseFactory.of(95, 13, -79.6952);
    private final Pose backUpFlowerSegment1Start = poseFactory.of(95, 13, 270);
    private final Pose backUpFlowerSegment1End = poseFactory.of(95, 13, 270);
    private final Pose backUpFlowerSegment2Target = poseFactory.of(87, 57, 0);
    private final Pose parkStart = poseFactory.of(95, 13, 270);
    private final Pose park = poseFactory.of(129.4736, 18.6456, 180);

    public Command autoRoutine() {
        return sequential(
                instant(() -> currentTargetHive = FRONT_CELL),
                instant(() -> {
                    intakeTransfer.toggleForward();
                    intakeTransfer.flowerIntakeUp();
                    outtake.close();
                }),


                parallel(
                        follow(follower, toShootingPosition()),
                        instant(() -> intakeTransfer.flowerIntakeDown())
                ),

                // Start timeout
                instant(() -> {
                    tagTimer.reset();
                    tagFound = false;
                }),

                // Wait for AprilTag OR timeout
                waitUntil(() -> autoAimController.limelight.hasCenterTarget || tagTimer.milliseconds() > TAG_TIMEOUT_MS),

                // Record whether we actually found the tag
                instant(() -> tagFound = autoAimController.limelight.hasCenterTarget),

                // Choose what to do
                conditional(
                        () -> tagFound,

                        // SUCCESS: Continue normal autonomous
                        sequential(
                                waitMs(3000),
                                aimAndShoot(),

                                follow(follower, intakeFlower()),
                                waitMs(1500),

                                follow(follower, backUpFlower()),
                                aimAndShoot()
                        ),

                        // FAILURE: Skip everything and park
                        sequential(
                                instant(() -> telemetry.addData("Auto", "AprilTag timeout! Parking."))
                        )
                ),
                follow(follower, park())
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
        intakeTransfer = new IntakeTransferController(hardwareMap);
        outtake = new OuttakeController(hardwareMap);
        shooter = new AutoShooter(outtake);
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
                intakeTransfer.update();

                if (shouldAutoAim) {
                    ManualDrive.driveOrHold(follower, new DrivePowers(0, 0, autoAimController.rotation));
                }

                panels.addData("target flywheel velocity", shooter.targetVelocity());
                panels.addData("current flywheel velocity", shooter.currentVelocity());
                telemetry.addData("auto time", autoTimer.seconds());
                telemetry.addData("auto aim rotation", autoAimController.rotation);
                telemetry.addData("x", robot.x());
                telemetry.addData("y", robot.y());
                telemetry.addData("heading", robot.heading());

                if (follower.currentPath() != null) {
                    telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                    telemetry.addData("Path number", follower.pathIndex());
                }

                panels.update(telemetry);
            }

        } finally {
            OpModeStorage.autonomousEndPose = follower.pose();
        }
    }

    public Path toShootingPosition() {
        return curve(start, toShootingPositionControl1, toShootingPosition).heading(Interpolator.piecewise().until(0.5, Interpolator.constant(toShootingPositionSegment1Heading)).until(1, Interpolator.facingPoint(toShootingPositionSegment2Target).reverse()));
    }

    public Path intakeFlower() {
        return line(toShootingPosition, intakeFlower).constant(intakeFlower);
    }

    public Path backUpFlower() {
        return line(intakeFlower, backUpFlower).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(backUpFlowerSegment1Start, backUpFlowerSegment1End)).until(1, Interpolator.facingPoint(backUpFlowerSegment2Target).reverse()));
    }

    public Path park() {
        return line(parkStart, park).linear(parkStart, park);
    }
}
