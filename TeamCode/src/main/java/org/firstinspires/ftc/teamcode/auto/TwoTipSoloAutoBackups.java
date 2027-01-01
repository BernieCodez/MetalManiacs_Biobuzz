package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static org.firstinspires.ftc.teamcode.auto.JamDetector.follow;

import com.pedropathing.ivy.Command;

public class TwoTipSoloAutoBackups {
    private static final double LATEST_RETRY_START_SEC = 21;

    private final TwoTipSoloAuto auto;

    public TwoTipSoloAutoBackups(TwoTipSoloAuto auto) {
        this.auto = auto;
    }

    public Command goBackToFirstTip() {
        return sequential(
                instant(() -> auto.shooter.clearBaseVelocity()),
                auto.extras.followAndRaiseWedge(auto.flowerToShootOne()),
                auto.shooter.waitForArrival(),
                auto.shooter.shoot(),
                follow(auto.follower, auto.parkFromFront())
        );
    }

    public Command goBackFromRear() {
        return conditional(
                () -> auto.shooter.matchSeconds() < LATEST_RETRY_START_SEC,
                shootFrontAgain(),
                follow(auto.follower, auto.parkAtEnd())
        );
    }

    private Command shootFrontAgain() {
        return sequential(
                instant(() -> {
                    auto.intakeTransferController.lockFlowerIntakeUp();
                    auto.shooter.clearBaseVelocity();
                }),
                follow(auto.follower, auto.rearToShootOne()),
                auto.shooter.waitForArrival(),
                auto.shooter.shoot(),
                follow(auto.follower, auto.parkFromFront())
        );
    }
}
