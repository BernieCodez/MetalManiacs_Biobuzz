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
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;

import static org.firstinspires.ftc.teamcode.Config.*;
import org.firstinspires.ftc.teamcode.controllers.IntakeTransferController;
import org.firstinspires.ftc.teamcode.controllers.OuttakeController;
import org.firstinspires.ftc.teamcode.controllers.AutoAimController;

@Autonomous(name = "OneTipFarSideAuto", group = "Autonomous")
public class OneTipFarSideAuto extends LinearOpMode {
    private static final double REAR_SHOT_FLYWHEEL_VELOCITY = 1250;//1115
    private static final double WAIT_FOR_TIP_UNTIL_SEC = 24;

    private Follower follower;

    private IntakeTransferController intakeTransferController;
    private OuttakeController outtakeController;
    private AutoShooter shooter;
    private AutoAimController autoAimController;
    private AutoExtras extras;

    private final Alliance alliance = currentAlliance;

    private final Alliance.Hive REAR_CELL = alliance == Alliance.BLUE ? alliance.BOTTOM : alliance.TOP;

    private final PoseFactory poseFactory = alliance == Alliance.BLUE
            ? PoseFactory.degrees()
            : PoseFactory.degrees().mirrorX(72).mirrorY(72);

    private final Pose start = poseFactory.of(87.289, 3.6556, -89.69);
    private final Pose shootOne = poseFactory.of(81, 8, -93.5035);
    private final Pose shootOneSegment1Target = poseFactory.of(84, 57, 0);
    private final Pose parkAtEnd = poseFactory.of(133.6, 26, 180);
    private final Pose parkAtEndControl1 = poseFactory.of(84, 34, 0);

    public Command autoRoutine() {
        return sequential(
                instant(() -> {
                    intakeTransferController.toggleForward();
                    intakeTransferController.flowerIntakeUp();
                    outtakeController.close();
                }),
                instant(() -> {
                    shooter.currentTargetHive = REAR_CELL;
                    shooter.setBaseVelocity(REAR_SHOT_FLYWHEEL_VELOCITY);
                }),
                waitMs(500),
                follow(follower, shootOne()),
                waitMs(5000),
                shooter.shootIfTipped(WAIT_FOR_TIP_UNTIL_SEC),
                follow(follower, parkAtEnd())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        JamDetector.init(hardwareMap);
        intakeTransferController = new IntakeTransferController(hardwareMap);
        outtakeController = new OuttakeController(hardwareMap);
        autoAimController = new AutoAimController(hardwareMap);
        shooter = new AutoShooter(outtakeController, follower, autoAimController);
        extras = new AutoExtras(telemetry, follower, intakeTransferController, autoAimController, shooter);
        follower.setPose(start);
        follower.update();

        try {
            waitForStart();
            shooter.startMatch();
            schedule(autoRoutine());

            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();

                Pose robot = follower.pose();
                if (shooter.currentTargetHive != null) {
                    autoAimController.update(shooter.currentTargetHive, robot);
                }
                shooter.update();
                intakeTransferController.update();
                extras.update();
            }
        } finally {
            OpModeStorage.autonomousEndPose = follower.pose();
        }
    }

    public Path shootOne() {
        return line(start, shootOne).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(shootOneSegment1Target).reverse()));
    }

    public Path parkAtEnd() {
        return curve(shootOne, parkAtEndControl1, parkAtEnd).reverseTangent();
    }
}
