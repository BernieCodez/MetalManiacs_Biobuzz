
package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.teleop.BallCounter;
import org.firstinspires.ftc.teamcode.controllers.IntakeTransferController;
import org.firstinspires.ftc.teamcode.controllers.OuttakeController;

@Disabled
@Autonomous(name = "RedAuto2", group = "Autonomous")
public class RedAuto2 extends LinearOpMode {

    private Follower follower;

    private BallCounter ballCounter;
    private IntakeTransferController intakeTransferController;
    private OuttakeController outtakeController;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(3.9781, 71.3295, 90);
    private final Pose goForward = poseFactory.of(10.5575, 71.2624, -17.8332);
    private final Pose parkAtEnd = poseFactory.of(9.7743, 121.3499, 90.8958);

    public Command autoRoutine() {
        return sequential(
                instant(() -> {
                    intakeTransferController.setPower(1);
                    intakeTransferController.flowerIntakeUp();
                    outtakeController.close();
                }),
                follow(follower, goForward()),
                follow(follower, parkAtEnd())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        BallCounter ballCounter = new BallCounter(hardwareMap);        intakeTransferController = new IntakeTransferController(hardwareMap, ballCounter);
        outtakeController = new OuttakeController(hardwareMap, ballCounter);

        follower.setPose(start);
        follower.update();

        ElapsedTime autoTimer = new ElapsedTime();

        try {
            waitForStart();
            if (isStopRequested()) return;

            autoTimer.reset();
            schedule(autoRoutine());

            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();

                intakeTransferController.update();

                Pose robot = follower.pose();

                telemetry.addData("auto time", autoTimer.seconds());
                telemetry.addData("Balls Stored", ballCounter.ballCount);
                telemetry.addData("Intake Full", ballCounter.isFull());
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
            intakeTransferController.stop();
            OpModeStorage.autonomousEndPose = follower.pose();
        }
    }

    public Path goForward() {
        return line(start, goForward).tangent();
    }

    public Path parkAtEnd() {
        return line(goForward, parkAtEnd).tangent();
    }
}
