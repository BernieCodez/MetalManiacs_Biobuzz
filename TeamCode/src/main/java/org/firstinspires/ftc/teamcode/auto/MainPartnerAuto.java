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

@Autonomous(name = "MainPartnerAuto", group = "Autonomous")
public class MainPartnerAuto extends LinearOpMode {
    private Follower follower;

    private IntakeTransferController intakeTransferController;
    private OuttakeController outtakeController;
    private AutoShooter shooter;
    private AutoAimController autoAimController;
    private AutoExtras extras;

    private final Alliance alliance = currentAlliance;

    private final Alliance.Hive FRONT_CELL = alliance == Alliance.BLUE ? alliance.TOP : alliance.BOTTOM;

    private final PoseFactory poseFactory = alliance == Alliance.BLUE
            ? PoseFactory.degrees()
            : PoseFactory.degrees().mirrorX(72).mirrorY(72);

    private final Pose start = poseFactory.of(87.289, 140.3444, 89.69);
    private final Pose shootOne = poseFactory.of(87, 139, 90);
    private final Pose shootOneSegment1Target = poseFactory.of(87, 87, 0);
    private final Pose faceGarden = poseFactory.of(141, 128, 90);
    private final Pose pickUpGarden = poseFactory.of(141, 136, 90);
    private final Pose pushFlower = poseFactory.of(133.1, 98.5, 0);
    private final Pose pushFlowerControl1 = poseFactory.of(112, 98.5, 0);
    private final Pose pushFlowerSegment1Target = poseFactory.of(140.15, 98.5, 0);
    private final Pose firstFlowerContact = poseFactory.of(137, 98.5, 0);
    private final Pose firstWiggleBack1 = poseFactory.of(129.5, 98.5, 0);
    private final Pose firstWiggleIn1 = poseFactory.of(137, 98.5, 0);
    private final Pose parkAtEnd = poseFactory.of(135.2291, 45.8434, 180);
    private final Pose parkAtEndControl1 = poseFactory.of(121.3313, 93.4981, 0);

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

                instant(() -> intakeTransferController.flowerIntakeDown()),
                follow(follower, faceGarden()),
                follow(follower, pickUpGarden()),
                follow(follower, backupGarden()),
                waitMs(250),
                follow(follower, pickUpAgainGarden()),
                waitMs(350),
                instant(() -> {
                    shooter.currentTargetHive = FRONT_CELL;
                    intakeTransferController.flowerIntakeUp();
                }),
                follow(follower, shootTwo()),
                shooter.shootIfTipped(),

                extras.followAndLowerWedge(pushFlower()),
                extras.pressIntoFirstFlower(firstFlowerContact),
                waitMs(1550),
                follow(follower, firstWiggleBack1()),
                follow(follower, firstWiggleIn1()),
                waitMs(1000),
                instant(() -> extras.undoPositionFix()),

                instant(() -> shooter.currentTargetHive = FRONT_CELL),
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
        return line(pickUpGarden, shootOne).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(shootOneSegment1Target).reverse()));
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

    public Path shootThree() {
        return line(pushFlower, shootOne).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(shootOneSegment1Target).reverse()));
    }

    public Path parkAtEnd() {
        return curve(shootOne, parkAtEndControl1, parkAtEnd).constant(parkAtEnd);
    }
}
