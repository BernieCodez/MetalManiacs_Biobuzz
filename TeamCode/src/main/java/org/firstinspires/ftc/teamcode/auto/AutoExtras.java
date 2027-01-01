package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static org.firstinspires.ftc.teamcode.auto.JamDetector.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.controllers.AutoAimController;
import org.firstinspires.ftc.teamcode.controllers.IntakeTransferController;
import org.firstinspires.ftc.teamcode.controllers.LocalizationController;

import java.util.Locale;
import java.util.function.BooleanSupplier;

public class AutoExtras {
    private static final long WEDGE_LOWER_DELAY_MS = 300;
    private static final long WEDGE_RAISE_DELAY_MS = 500;
    private static final double FLOWER_PRESS_POWER = 0.25;
    private static final long FLOWER_PRESS_MS = 450;
    private static final double MAX_FIX_SPEED = 2;
    private static final double MAX_FIX_IN = 4;
    private static final double VISION_MAX_ROTATION_POWER = 0.1;

    private final Follower follower;
    private final Telemetry telemetry;
    private final IntakeTransferController intake;
    private final AutoAimController autoAim;
    private final LocalizationController localization;
    private final AutoShooter shooter;

    private Command backupPlan = null;
    private double xFix = 0;
    private double yFix = 0;
    private String firstFlowerFix = "not run";
    private String secondFlowerFix = "not run";
    private String visionOffset = "no estimate yet";

    public AutoExtras(Telemetry telemetry, Follower follower, IntakeTransferController intake,
                      AutoAimController autoAim, AutoShooter shooter) {
        this.telemetry = telemetry;
        this.follower = follower;
        this.intake = intake;
        this.autoAim = autoAim;
        this.shooter = shooter;
        localization = new LocalizationController(autoAim.limelight, follower);
    }

    public void update() {
        if (backupPlan != null) {
            Scheduler.reset();
            schedule(backupPlan);
            backupPlan = null;
        }
        if (shooter.isSettling()) checkVision();
        showTelemetry();
    }

    public Command switchToBackupIf(BooleanSupplier problem, Command backup) {
        return conditional(
                problem,
                sequential(instant(() -> backupPlan = backup), waitUntil(() -> false)),
                instant(() -> {})
        );
    }

    public Command followAndLowerWedge(Path path) {
        return parallel(
                follow(follower, path),
                sequential(waitMs(WEDGE_LOWER_DELAY_MS), instant(this::lockWedgeDown))
        );
    }

    public Command followAndRaiseWedge(Path path) {
        return parallel(
                follow(follower, path),
                sequential(waitMs(WEDGE_RAISE_DELAY_MS), instant(() -> intake.lockFlowerIntakeUp()))
        );
    }

    public void lockWedgeDown() {
        intake.lockFlowerIntakeDown();
        intake.setFlowerIntakePressing(true);
    }

    public Command pressIntoFirstFlower(Pose contact) {
        return sequential(pressForward(), instant(() -> fixX(contact.x())));
    }

    public Command pressIntoSecondFlower(Pose contact) {
        return sequential(pressForward(), instant(() -> fixY(contact.y())));
    }

    private Command pressForward() {
        return sequential(
                instant(() -> follower.manual(FLOWER_PRESS_POWER, 0, 0)),
                waitMs(FLOWER_PRESS_MS)
        );
    }

    private void fixX(double realX) {
        double correction = realX - follower.pose().x();
        boolean accepted = canFix(correction);
        if (accepted) {
            follower.setX(realX);
            xFix = correction;
        }
        follower.stop();
        firstFlowerFix = describeFix(accepted, correction);
    }

    private void fixY(double realY) {
        double correction = realY - follower.pose().y();
        boolean accepted = canFix(correction);
        if (accepted) {
            follower.setY(realY);
            yFix = correction;
        }
        follower.stop();
        secondFlowerFix = describeFix(accepted, correction);
    }

    public void undoPositionFix() {
        if (xFix != 0) follower.setX(follower.pose().x() - xFix);
        if (yFix != 0) follower.setY(follower.pose().y() - yFix);
        xFix = 0;
        yFix = 0;
    }

    private boolean canFix(double correction) {
        return follower.velocity().linSpeed() < MAX_FIX_SPEED && Math.abs(correction) <= MAX_FIX_IN;
    }

    private String describeFix(boolean accepted, double correction) {
        return String.format(Locale.US, "%s %.2f in", accepted ? "applied" : "rejected", correction);
    }

    private void checkVision() {
        if (follower.velocity().linSpeed() >= MAX_FIX_SPEED
                || Math.abs(autoAim.rotation) > VISION_MAX_ROTATION_POWER) return;

        Pose before = follower.pose();
        localization.update();
        if (!localization.hasValidEstimate()) return;

        Pose vision = localization.getEstimatedPose();
        double turn = vision.heading() - before.heading();
        visionOffset = String.format(Locale.US, "x %.2f, y %.2f, heading %.1f, tags %d",
                vision.x() - before.x(),
                vision.y() - before.y(),
                Math.toDegrees(Math.atan2(Math.sin(turn), Math.cos(turn))),
                localization.getAcceptedTags());
    }

    private void showTelemetry() {
        telemetry.addData("first tip", shooter.firstTipStatus);
        telemetry.addData("intake jams cleared", intake.getJamCount());
        telemetry.addData("hive", shooter.hiveStatus);
        telemetry.addData("robot heading deg", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("vision status", localization.getStatus());
        telemetry.addData("vision minus odometry", visionOffset);
        telemetry.addData("flower 1 relocalize X", firstFlowerFix);
        telemetry.addData("flower 2 relocalize Y", secondFlowerFix);
        JamDetector.addTelemetry(telemetry);
        telemetry.update();
    }
}
