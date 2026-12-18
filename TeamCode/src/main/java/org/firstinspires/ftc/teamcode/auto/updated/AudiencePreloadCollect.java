package org.firstinspires.ftc.teamcode.auto.updated;
import org.firstinspires.ftc.teamcode.teleop.BallCounter;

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
import org.firstinspires.ftc.teamcode.teleop.BallCounter;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;

import org.firstinspires.ftc.teamcode.controllers.IntakeTransferController;
import static org.firstinspires.ftc.teamcode.Config.*;
import org.firstinspires.ftc.teamcode.controllers.OuttakeController;
import org.firstinspires.ftc.teamcode.controllers.AutoAimController;

@Autonomous(name = "Audience Collect Flower No Shoot (Shoot Second) v32", group = "Autonomous") //BOTTOM BTW SHOOT NON NECTAR SIDE
public class AudiencePreloadCollect extends LinearOpMode {
    private BallCounter ballCounter;

    private static final long AIM_MS = 400;
    private static final long SHOT_FINISH_MS = 250;
    private static final double CYCLE_TIME = 2000;
    private static final double SETTLE_DISTANCE_IN = 1.5;
    private static final long SETTLE_TIMEOUT_MS = 1500;
    private static final long TAG_TIMEOUT_MS = 15000; //15 seconds of wait time |15000
    private final ElapsedTime tagTimer = new ElapsedTime();
    private boolean tagFound = false;

    private static final double REAR_SHOT_FLYWHEEL_VELOCITY = 1150;
    private final ElapsedTime settleTimer = new ElapsedTime();

    private Follower follower;

    private IntakeTransferController intakeTransfer;
    private OuttakeController outtake;
    private AutoShooter shooter;
    private final TelemetryManager panels = Plugin.INSTANCE.getManager();
    private AutoAimController autoAim;
    private Alliance.Hive currentTargetHive = null;
    private boolean shouldAutoAim = false;

    private boolean shouldPark = false;

    private final Alliance alliance = currentAlliance;

    private final Alliance.Hive FRONT_CELL = alliance.TOP;
    private final Alliance.Hive REAR_CELL = alliance.BOTTOM;

    private final PoseFactory poseFactory = alliance == Alliance.BLUE
            ? PoseFactory.degrees()
            : PoseFactory.degrees().mirrorX(72).mirrorY(72);

    private final Pose start = poseFactory.of(82, 8, 270);
    private final Pose toShootingPosition = poseFactory.of(97, 20, -80); //was -80
    private final Pose toShootingPositionControl1 = poseFactory.of(90, 25, 0);
    private final Pose toShootingPositionSegment1Heading = poseFactory.of(97, 13, 270);
    private final Pose toShootingPositionSegment2Target = poseFactory.of(87, 57, 0);
    private final Pose intakeFlower = poseFactory.of(97, 11.5, 270);
    private final Pose backUpFlower = poseFactory.of(97, 20, -80);
    private final Pose backUpFlowerSegment1Start = poseFactory.of(1000, 1000, 270);
    private final Pose backUpFlowerSegment1End = poseFactory.of(1000, 1000, 270);
    private final Pose backUpFlowerSegment2Target = poseFactory.of(87, 57, 0);
    private final Pose parkStart = poseFactory.of(97, 13, 270);
    private final Pose park = poseFactory.of(138, 18.6456, 180);

    private final Pose otherStart = poseFactory.of(91.7, 18.7, 180);

    public Command autoRoutine() {
        return sequential(
                instant(() -> {
                    currentTargetHive = REAR_CELL;
                    shouldAutoAim = false;
                    intakeTransfer.toggleForward();
                    intakeTransfer.flowerIntakeUp();
                    outtake.close();
                    shooter.setBaseVelocity(1070);
                }),


                parallel(
                        follow(follower, toShootingPosition()),
                        instant(() -> intakeTransfer.flowerIntakeDown())
                ),

                // Start timeout
                instant(() -> {
                    tagTimer.reset();
                    tagFound = false;
                    shouldAutoAim = true;
                }),

                // Wait for AprilTag OR timeout
//                waitUntil(() -> autoAim.limelight.hasCenterTarget || tagTimer.milliseconds() > TAG_TIMEOUT_MS),
                waitMs(9000),
                // Record whether we actually found the tag
                instant(() -> tagFound = autoAim.limelight.hasCenterTarget),
                instant(() -> tagFound = true),

                // Choose what to do
                conditional(
                        () -> tagFound,

                        // SUCCESS: Continue normal autonomous
                        sequential(
                                instant(()->telemetry.addLine("SHOOTING")),
                                waitMs(3000),
                                aimAndShoot(),

                                follow(follower, intakeFlower()),
                                waitMs(1500),

                                follow(follower, backUpFlower()),
                                follow(follower, intakeFlower()),
                                waitMs(1500),
                                follow(follower, backUpFlower())
//                                aimAndShoot()
                        ),

                        // FAILURE: Skip everything and park
                        sequential(
                                instant(() -> {
                                    shouldPark = true;
                                    shouldAutoAim = false;
                                })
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
            steps[i++] = waitMs(CYCLE_TIME);
            steps[i++] = instant(shooter::closeGate);
        }
        return sequential(steps);
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        ballCounter = new BallCounter(hardwareMap);

        intakeTransfer = new IntakeTransferController(hardwareMap, ballCounter);
        outtake = new OuttakeController(hardwareMap, ballCounter);
        intakeTransfer = new IntakeTransferController(hardwareMap, ballCounter);
        outtake = new OuttakeController(hardwareMap, ballCounter);
        shooter = new AutoShooter(outtake);
        autoAim = new AutoAimController(hardwareMap);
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
                    autoAim.update(currentTargetHive, robot);
                    telemetry.addLine("Auto aim being updated");
                }
                shooter.update();
                intakeTransfer.update();

                if (shouldAutoAim) {
                    ManualDrive.driveOrHold(follower, new DrivePowers(0, 0, autoAim.rotation));
                }

                panels.addData("target flywheel velocity", shooter.targetVelocity());
                panels.addData("current flywheel velocity", shooter.currentVelocity());
                telemetry.addLine();
                telemetry.addData("limelight tags", autoAim.limelight.hasCenterTarget);
                telemetry.addData("sees tag", tagFound);
                telemetry.addData("auto time", autoTimer.seconds());
                telemetry.addData("Should park", shouldPark);
                String allianceName = alliance == Alliance.BLUE ? "Blue" : "Red";
                telemetry.addData("Alliance", allianceName);
                telemetry.addLine();
                telemetry.addData("auto aim rotation", autoAim.rotation);
                telemetry.addData("x", robot.x());
                telemetry.addData("y", robot.y());
                telemetry.addData("heading", robot.heading());

                if (follower.currentPath() != null) {
                    telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                    telemetry.addData("Path number", follower.pathIndex());
                    telemetry.addData("Path", follower.currentPath().toString());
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
        return line(toShootingPosition, park).linear(toShootingPosition, park);
    }
}
