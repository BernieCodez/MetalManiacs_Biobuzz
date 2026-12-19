package org.firstinspires.ftc.teamcode.controllers;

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
import org.firstinspires.ftc.teamcode.auto.AutoShooter;

public class AutonomousController {
    private static final double JAM_VELOCITY_THRESHOLD = 1.0;
    private static final double JAM_DURATION_SECONDS = 0.35;

    private final ElapsedTime jamTimer = new ElapsedTime();
    private boolean robotWasSlow = false;
    private Follower follower;
    public AutonomousController(Follower follower){
        this.follower = follower;
    }

    private Command detectPathJam() {
        return Command.build()

                //reset detection
                .setStart(() -> {
                    jamTimer.reset();
                    robotWasSlow = false;
                })

                //constantly monitor velocity
                .setExecute(() -> {
                    double speed = Math.abs(follower.tangentialVelocity()); //get magnitude of velo

                    if (speed < JAM_VELOCITY_THRESHOLD) { //if robot is too slow

                        //start timing when the robot first slows down
                        if (!robotWasSlow) {
                            jamTimer.reset();
                            robotWasSlow = true;
                        }

                    } else {
                        //robot is moving again
                        robotWasSlow = false; //reset the detection
                    }
                })

                //finish when the robot has been slow for too long
                .setDone(() -> robotWasSlow && jamTimer.seconds() >= JAM_DURATION_SECONDS);
    }

    public Command followWithJamDetection(Path current, Path next) {
        return sequential(

                //race runs actions in parallel except it terminates when the fastest action completes
                race(
                        follow(follower, current),
                        detectPathJam()
                ),

                //proceed to next path whether or not previous path completed
                follow(follower, next)
        );
    }
}
