package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class JamDetector {
    private static final double BACK_UP_DISTANCE_IN = 0.5;
    private static final double BACK_UP_POWER = 0.3;
    private static final long BACK_UP_TIMEOUT_MS = 500;

    private static DcMotorEx frontLeft, frontRight;
    private static final ElapsedTime jamTimer = new ElapsedTime();
    private static double robotSpeed, leftSpeed, rightSpeed;
    private static int jamCount;
    private static final ElapsedTime backUpTimer = new ElapsedTime();
    private static boolean backingUp;
    private static Pose backUpStart;
    private static Vector2D backUpDirection;
    private static double backUpDistance;

    public static void init(HardwareMap hardwareMap) {
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        jamCount = 0;
        backingUp = false;
        backUpDistance = 0;
    }

    public static CommandBuilder follow(Follower follower, Path path) {
        return new CommandBuilder()
                .setStart(() -> {
                    backingUp = false;
                    follower.follow(path);
                    jamTimer.reset();
                })
                .setDone(() -> {
                    if (backingUp) return updateBackUp(follower, path);

                    robotSpeed = follower.velocity().linSpeed();
                    leftSpeed = Math.abs(frontLeft.getVelocity());
                    rightSpeed = Math.abs(frontRight.getVelocity());
                    boolean stuck = robotSpeed < 4 && leftSpeed < 400 && rightSpeed < 400;
                    if (!stuck) jamTimer.reset();
                    if (jamTimer.milliseconds() > 1000) {
                        jamCount++;
                        startBackUp(follower);
                        return false;
                    }
                    return follower.atParametricEnd();
                });
    }

    private static void startBackUp(Follower follower) {
        backUpStart = follower.pose();
        Vector2D tangent = follower.closestTangent();
        backUpDirection = tangent == null || tangent.isZero()
                ? Vector2D.unit(backUpStart.heading()).times(-1)
                : tangent.normalized().times(-1);
        backUpDistance = 0;
        backingUp = true;
        backUpTimer.reset();
        driveBackUp(follower);
    }

    private static boolean updateBackUp(Follower follower, Path path) {
        Pose pose = follower.pose();
        backUpDistance = Vector2D.cartesian(pose.x() - backUpStart.x(), pose.y() - backUpStart.y())
                .dot(backUpDirection);
        if (backUpDistance >= BACK_UP_DISTANCE_IN || backUpTimer.milliseconds() > BACK_UP_TIMEOUT_MS) {
            backingUp = false;
            follower.follow(path);
            return true;
        }
        driveBackUp(follower);
        return false;
    }

    private static void driveBackUp(Follower follower) {
        Vector2D powers = backUpDirection.times(BACK_UP_POWER);
        follower.manual(ManualDrive.fieldCentric(
                new DrivePowers(powers.x(), powers.y(), 0), follower.pose().heading()));
    }

    public static void addTelemetry(Telemetry telemetry) {
        telemetry.addData("jam robot speed (need < 4)", robotSpeed);
        telemetry.addData("jam frontLeft ticks/s (need < 400)", leftSpeed);






        telemetry.addData("jam frontRight ticks/s (need < 400)", rightSpeed);
        telemetry.addData("jam stuck ms (skips at 1000)", jamTimer.milliseconds());
        telemetry.addData("jam skips so far", jamCount);
        telemetry.addData("jam last back up in", backUpDistance);
    }
}
