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

@Autonomous(name = "MinorPartnerAuto", group = "Autonomous")
public class MinorPartnerAuto extends LinearOpMode {
    private static final double PRELOAD_FLYWHEEL_VELOCITY = 1200;
    private static final double REAR_SHOT_FLYWHEEL_VELOCITY = 1250;//1115
    private static final long WAIT_BEFORE_PRELOAD_MS = 5000;
    private static final double WAIT_FOR_TIP_UNTIL_SEC = 24;
    private static final double LATEST_FLOWER_START_SEC = 17;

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

    private final Pose start = poseFactory.of(85.3292, 5.1915, 90);
    private final Pose shootPreloads = poseFactory.of(80, 9.9471, -90);
    private final Pose shootPreloadsSegment1Target = poseFactory.of(84, 57, 0);
    private final Pose pickUpFlowerPollen = poseFactory.of(98, 5.5, -90);
    private final Pose pickUpFlowerPollenControl1 = poseFactory.of(98, 28, 0);
    private final Pose secondFlowerContact = poseFactory.of(98, 5.5, -90);
    private final Pose secondWiggleBack1 = poseFactory.of(98, 10, -90);
    private final Pose secondWiggleIn1 = poseFactory.of(98, 4.5, -90);
    private final Pose shootRear = poseFactory.of(81, 8, -93.5035);
    private final Pose shootRearSegment1Target = poseFactory.of(84, 57, 0);
    private final Pose park = poseFactory.of(133.6, 26, 180);

    public Command autoRoutine() {
        return sequential(
                instant(() -> {
                    shooter.setBaseVelocity(PRELOAD_FLYWHEEL_VELOCITY);
                    intakeTransferController.toggleForward();
                    intakeTransferController.flowerIntakeUp();
                    outtakeController.close();
                }),
                waitMs(WAIT_BEFORE_PRELOAD_MS),
                instant(() -> shooter.currentTargetHive = REAR_CELL),
                follow(follower, shootPreloads()),
                shooter.shootIfTipped(WAIT_FOR_TIP_UNTIL_SEC),
                extras.switchToBackupIf(() -> shooter.shotSkipped || shooter.matchSeconds() >= LATEST_FLOWER_START_SEC, follow(follower, parkFromPreloads())),

                instant(() -> extras.lockWedgeDown()),
                follow(follower, pickUpFlowerPollen()),
                extras.pressIntoSecondFlower(secondFlowerContact),
                waitMs(1550),
                follow(follower, secondWiggleBack1()),
                follow(follower, secondWiggleIn1()),
                waitMs(1000),
                instant(() -> extras.undoPositionFix()),

                instant(() -> {
                    shooter.currentTargetHive = REAR_CELL;
                    shooter.setBaseVelocity(REAR_SHOT_FLYWHEEL_VELOCITY);
                }),
                follow(follower, shootRear()),
                instant(() -> intakeTransferController.setFlowerIntakePressing(false)),
                shooter.shootIfTipped(),
                follow(follower, park())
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

    public Path shootPreloads() {
        return line(start, shootPreloads).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(shootPreloadsSegment1Target).reverse()));
    }

    public Path pickUpFlowerPollen() {
        return curve(shootPreloads, pickUpFlowerPollenControl1, pickUpFlowerPollen).constant(pickUpFlowerPollen).with(Constants.foresightConfig.maxPathSpeed.at(0.85));
    }

    public Path secondWiggleBack1() {
        return line(secondWiggleIn1, secondWiggleBack1).constant(secondWiggleIn1);
    }

    public Path secondWiggleIn1() {
        return line(secondWiggleBack1, secondWiggleIn1).constant(secondWiggleIn1);
    }

    public Path shootRear() {
        return line(pickUpFlowerPollen, shootRear).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(shootRearSegment1Target).reverse()));
    }

    public Path park() {
        return line(shootRear, park).constant(park);
    }

    public Path parkFromPreloads() {
        return line(shootPreloads, park).constant(park);
    }
}
