package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.*;
import static org.firstinspires.ftc.teamcode.auto.JamDetector.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;

import static org.firstinspires.ftc.teamcode.Config.*;

@Autonomous(name = "ParkAuto", group = "Autonomous")
public class ParkAuto extends LinearOpMode {
    private Follower follower;

    private final Alliance alliance = currentAlliance;

    private final PoseFactory poseFactory = alliance == Alliance.BLUE
            ? PoseFactory.degrees()
            : PoseFactory.degrees().mirrorX(72).mirrorY(72);

    private final Pose start = poseFactory.of(140.0219, 72.6705, 180);
    private final Pose move1 = poseFactory.of(132.8529, 72.5411, -178.9659);
    private final Pose park = poseFactory.of(131, 16.5, -72);
    private final Pose parkSegment1Target = poseFactory.of(135, 4, 0);

    public Command autoRoutine() {
        return sequential(
                follow(follower, move1()),
                follow(follower, park())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        JamDetector.init(hardwareMap);
        follower.setPose(start);
        follower.update();

        try {
            waitForStart();
            schedule(autoRoutine());

            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();
            }
        } finally {
            OpModeStorage.autonomousEndPose = follower.pose();
        }
    }

    public Path move1() {
        return line(start, move1).tangent();
    }

    public Path park() {
        return line(move1, park).heading(Interpolator.piecewise().until(1, Interpolator.facingPoint(parkSegment1Target)));
    }
}
