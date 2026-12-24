package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class JamDetector {
    private static DcMotorEx frontLeft;
    private static final ElapsedTime jamTimer = new ElapsedTime();

    public static void init(HardwareMap hardwareMap) {
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
    }

    public static CommandBuilder follow(Follower follower, Path path) {
        return new CommandBuilder()
                .setStart(() -> {
                    follower.follow(path);
                    jamTimer.reset();
                })
                .setDone(() -> {
                    boolean stuck = follower.velocity().linSpeed() < 2 && Math.abs(frontLeft.getVelocity()) > 300;
                    if (!stuck) jamTimer.reset();
                    return follower.atParametricEnd() || jamTimer.milliseconds() > 500;
                });
    }
}
