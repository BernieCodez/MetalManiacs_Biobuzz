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

@Autonomous(name = "TwoTipSoloAuto", group = "Autonomous")
public class TwoTipSoloAuto extends LinearOpMode {
    private static final double REAR_SHOT_FLYWHEEL_VELOCITY = 1250;//1115

    Follower follower;

    IntakeTransferController intakeTransferController;
    private OuttakeController outtakeController;
    AutoShooter shooter;
    private AutoAimController autoAimController;
    AutoExtras extras;
    private TwoTipSoloAutoBackups backups;

    private final Alliance alliance = currentAlliance;

    private final Alliance.Hive FRONT_CELL = alliance == Alliance.BLUE ? alliance.TOP : alliance.BOTTOM;
    private final Alliance.Hive REAR_CELL = alliance == Alliance.BLUE ? alliance.BOTTOM : alliance.TOP;

    private final PoseFactory poseFactory = alliance == Alliance.BLUE
            ? PoseFactory.degrees()
            : PoseFactory.degrees().mirrorX(72).mirrorY(72);

    private final Pose start = poseFactory.of(87.289, 140.3444, 89.69);
    private final Pose shootOne = poseFactory.of(87, 139, 90);
    private final Pose shootOneSegment1Target = poseFactory.of(87, 87, 0);
    private final Pose pushFlower = poseFactory.of(133.1, 98.5, 0);
    private final Pose pushFlowerControl1 = poseFactory.of(112, 98.5, 0);
    private final Pose pushFlowerSegment1Target = poseFactory.of(140.15, 98.5, 0);
    private final Pose firstFlowerContact = poseFactory.of(137, 98.5, 0);
    private final Pose firstWiggleBack1 = poseFactory.of(129.5, 98.5, 0);
    private final Pose firstWiggleIn1 = poseFactory.of(137, 98.5, 0);
    private final Pose shootTwo = poseFactory.of(81, 8, -93.5035);
    private final Pose shootTwoControl1 = poseFactory.of(122, 98.5, 0);
    private final Pose shootTwoControl2 = poseFactory.of(126, 28, 0);
    private final Pose shootTwoSegment2Target = poseFactory.of(84, 57, 0);
    private final Pose pickUpFlowerPollen = poseFactory.of(98, 5.5, -90);
    private final Pose pickUpFlowerPollenControl1 = poseFactory.of(98, 28, 0);
    private final Pose secondFlowerContact = poseFactory.of(98, 5.5, -90);
    private final Pose secondWiggleBack1 = poseFactory.of(98, 10, -90);
    private final Pose secondWiggleIn1 = poseFactory.of(98, 4.5, -90);
    private final Pose shootThree = poseFactory.of(81, 8, -93.5035);
    private final Pose shootThreeSegment1Target = poseFactory.of(84, 57, 0);
    private final Pose parkAtEnd = poseFactory.of(135.2291, 45.8434, 180);
    private final Pose rearToShootOneControl1 = poseFactory.of(128, 45, 0);
    private final Pose rearToShootOneControl2 = poseFactory.of(128, 105, 0);
    private final Pose parkFromFrontControl1 = poseFactory.of(121.3313, 93.4981, 0);

    public Command autoRoutine() {
        return sequential(
                instant(() -> shooter.currentTargetHive = FRONT_CELL),
                follow(follower, shootOne()),
                instant(() -> {
                    intakeTransferController.toggleForward();
                    intakeTransferController.flowerIntakeUp();
                    outtakeController.close();
                }),
                shooter.waitForSpinUp(),
                shooter.shoot(),

                extras.followAndLowerWedge(pushFlower()),
                extras.pressIntoFirstFlower(firstFlowerContact),
                shooter.checkFirstTip(FRONT_CELL),
                follow(follower, firstWiggleBack1()),
                follow(follower, firstWiggleIn1()),
                waitMs(1000),
                instant(() -> extras.undoPositionFix()),
                extras.switchToBackupIf(() -> shooter.firstTipMissed, backups.goBackToFirstTip()),

                instant(() -> {
                    shooter.currentTargetHive = REAR_CELL;
                    shooter.setBaseVelocity(REAR_SHOT_FLYWHEEL_VELOCITY);
                }),
                follow(follower, shootTwo()),
                instant(() -> intakeTransferController.setFlowerIntakePressing(false)),
                shooter.shootIfTipped(),
                extras.switchToBackupIf(() -> shooter.shotSkipped, backups.goBackFromRear()),

                instant(() -> extras.lockWedgeDown()),
                follow(follower, pickUpFlowerPollen()),
                extras.pressIntoSecondFlower(secondFlowerContact),
                waitMs(1550),
                follow(follower, secondWiggleBack1()),
                follow(follower, secondWiggleIn1()),
                waitMs(1000),
                instant(() -> extras.undoPositionFix()),

                instant(() -> shooter.currentTargetHive = REAR_CELL),
                follow(follower, shootThree()),
                instant(() -> intakeTransferController.setFlowerIntakePressing(false)),
                shooter.shootIfTipped(),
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
        backups = new TwoTipSoloAutoBackups(this);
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

    public Path pushFlower() {
        return curve(shootOne, pushFlowerControl1, pushFlower).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(pushFlowerSegment1Target))).with(Constants.foresightConfig.maxPathSpeed.at(0.85));
    }

    public Path firstWiggleBack1() {
        return line(firstWiggleIn1, firstWiggleBack1).constant(firstWiggleIn1);
    }

    public Path firstWiggleIn1() {
        return line(firstWiggleBack1, firstWiggleIn1).constant(firstWiggleIn1);
    }

    public Path shootTwo() {
        return curve(pushFlower, shootTwoControl1, shootTwoControl2, shootTwo).heading(Interpolator.piecewise().until(0.15, Interpolator.constant(pushFlower)).until(1, Interpolator.facingPoint(shootTwoSegment2Target).reverse()));
    }

    public Path pickUpFlowerPollen() {
        return curve(shootTwo, pickUpFlowerPollenControl1, pickUpFlowerPollen).constant(pickUpFlowerPollen).with(Constants.foresightConfig.maxPathSpeed.at(0.85));
    }

    public Path secondWiggleBack1() {
        return line(secondWiggleIn1, secondWiggleBack1).constant(secondWiggleIn1);
    }

    public Path secondWiggleIn1() {
        return line(secondWiggleBack1, secondWiggleIn1).constant(secondWiggleIn1);
    }

    public Path shootThree() {
        return line(pickUpFlowerPollen, shootThree).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(shootThreeSegment1Target).reverse()));
    }

    public Path parkAtEnd() {
        return line(shootThree, parkAtEnd).constant(parkAtEnd);
    }

    public Path flowerToShootOne() {
        return line(pushFlower, shootOne).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(shootOneSegment1Target).reverse()));
    }

    public Path rearToShootOne() {
        return curve(shootTwo, rearToShootOneControl1, rearToShootOneControl2, shootOne).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(shootOneSegment1Target).reverse()));
    }

    public Path parkFromFront() {
        return curve(shootOne, parkFromFrontControl1, parkAtEnd).constant(parkAtEnd);
    }
}
