package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class JamDetector {
    private static DcMotorEx frontLeft, frontRight;
    private static final ElapsedTime jamTimer = new ElapsedTime();
    private static double robotSpeed, leftSpeed, rightSpeed;
    private static int jamCount;

    public static void init(HardwareMap hardwareMap) {
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        jamCount = 0;
    }

    public static CommandBuilder follow(Follower follower, Path path) {
        return new CommandBuilder()
                .setStart(() -> {
                    follower.follow(path);
                    jamTimer.reset();
                })
                .setDone(() -> {
                    robotSpeed = follower.velocity().linSpeed();
                    leftSpeed = Math.abs(frontLeft.getVelocity());
                    rightSpeed = Math.abs(frontRight.getVelocity());
                    boolean stuck = robotSpeed < 4 && leftSpeed < 400 && rightSpeed < 400;
                    if (!stuck) jamTimer.reset();
                    if (jamTimer.milliseconds() > 1000) {
                        jamCount++;
                        return true;
                    }
                    return follower.atParametricEnd();
                });
    }

    public static void addTelemetry(Telemetry telemetry) {
        telemetry.addData("jam robot speed (need < 4)", robotSpeed);
        telemetry.addData("jam frontLeft ticks/s (need < 400)", leftSpeed);






        telemetry.addData("jam frontRight ticks/s (need < 400)", rightSpeed);
        telemetry.addData("jam stuck ms (skips at 1000)", jamTimer.milliseconds());
        telemetry.addData("jam skips so far", jamCount);
    }
}
