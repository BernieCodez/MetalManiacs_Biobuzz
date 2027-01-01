package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static org.firstinspires.ftc.teamcode.Config.*;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.controllers.AutoAimController;
import org.firstinspires.ftc.teamcode.controllers.OuttakeController;
import org.firstinspires.ftc.teamcode.controllers.TipDetector;
import org.firstinspires.ftc.teamcode.hardware.Limelight;

import java.util.Locale;

@Configurable
public class AutoShooter {

    public static long SHOT_OPEN_MS = 1600;
    public static long SHOT_GAP_MS = 400;
    public static int GATE_OPENS_PER_SHOOT = 1;
    public static boolean NECTAR_GATE_ONLY = false;
    public static double SHOT_FLYWHEEL_VELOCITY = 1280;
    public static boolean RAMP_ENABLED = false;
    public static double RAMP_START_MS = 30;
    public static double RAMP_DURATION_MS = 5000;
    public static double RAMP_AMOUNT = 300;

    private static final long GATE_OPEN_MS = 1350;
    private static final long SPIN_UP_MIN_MS = 500;
    private static final long SPIN_UP_MAX_MS = 2950;
    private static final long SPIN_UP_HOLD_MS = 200;
    private static final double SETTLE_DISTANCE_IN = 1.5;
    private static final long SETTLE_TIMEOUT_MS = 1500;
    private static final long SHOT_SETTLE_MS = 100;
    private static final long HEADING_SETTLE_TIMEOUT_MS = 500;
    private static final double HEADING_SETTLE_DEG = 2;
    private static final long ARRIVE_TIMEOUT_MS = 3000;
    private static final double ARRIVE_MAX_SPEED = 2;
    private static final long HIVE_DETECT_TIMEOUT_MS = 1500;
    private static final long TIP_WATCH_START_MS = 650;
    private static final long TIP_WATCH_MS = 900;
    private static final long TIP_WATCH_EXTRA_MS = 1000;

    private final OuttakeController outtake;
    private final ElapsedTime gateTimer = new ElapsedTime();
    private boolean gateOpen = false;
    private Double baseVelocityOverride = null;

    private Follower follower;
    private AutoAimController autoAim;
    private TipDetector tipDetector;
    public Alliance.Hive currentTargetHive = null;

    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime atSpeedTimer = new ElapsedTime();
    private boolean watchingTip = false;
    private boolean settling = false;
    public boolean firstTipMissed = false;
    public boolean shotSkipped = false;
    public String firstTipStatus = "not checked";
    public String hiveStatus = "not checked";

    public AutoShooter(OuttakeController outtake) {
        this.outtake = outtake;
    }

    public AutoShooter(OuttakeController outtake, Follower follower, AutoAimController autoAim) {
        this(outtake);
        this.follower = follower;
        this.autoAim = autoAim;
        tipDetector = new TipDetector(autoAim.limelight);
    }

    public void startMatch() {
        matchTimer.reset();
    }

    public double matchSeconds() {
        return matchTimer.seconds();
    }

    public Command waitForSpinUp() {
        return sequential(
                instant(() -> {
                    timer.reset();
                    atSpeedTimer.reset();
                }),
                waitUntil(() -> {
                    if (!outtake.flywheel.atTargetVelocity()) atSpeedTimer.reset();
                    boolean ready = timer.milliseconds() >= SPIN_UP_MIN_MS
                            && atSpeedTimer.milliseconds() >= SPIN_UP_HOLD_MS;
                    return ready || timer.milliseconds() >= SPIN_UP_MAX_MS;
                })
        );
    }

    public Command shoot() {
        return sequential(
                instant(timer::reset),
                waitUntil(() -> follower.distanceToEndpoint() < SETTLE_DISTANCE_IN || timer.milliseconds() > SETTLE_TIMEOUT_MS),
                instant(() -> settling = true),
                waitMs(SHOT_SETTLE_MS),
                waitUntil(() -> headingSettled() || timer.milliseconds() > HEADING_SETTLE_TIMEOUT_MS),
                instant(() -> settling = false),
                openGates(),
                instant(() -> currentTargetHive = null)
        );
    }

    private Command openGates() {
        Command shots = openGateOnce();
        for (int i = 1; i < GATE_OPENS_PER_SHOOT; i++) {
            shots = sequential(shots, waitMs(SHOT_GAP_MS), openGateOnce());
        }
        return shots;
    }

    private Command openGateOnce() {
        return sequential(instant(this::openGate), waitMs(GATE_OPEN_MS), instant(this::closeGate));
    }

    public Command shootIfTipped() {
        return shootIfTipped(0);
    }

    public Command shootIfTipped(double keepWaitingUntilSec) {
        return sequential(
                instant(this::startWatchingTip),
                waitForArrival(),
                instant(timer::reset),
                waitUntil(() -> tipDetector.isSeen()
                        || timer.milliseconds() > HIVE_DETECT_TIMEOUT_MS && matchSeconds() > keepWaitingUntilSec),
                instant(() -> {
                    watchingTip = false;
                    hiveStatus = describeHiveCheck();
                    shotSkipped = !tipDetector.isSeen();
                }),
                conditional(
                        () -> shotSkipped,
                        instant(() -> currentTargetHive = null),
                        shoot()
                )
        );
    }

    public Command checkFirstTip(Alliance.Hive hive) {
        return sequential(
                waitMs(TIP_WATCH_START_MS),
                instant(() -> currentTargetHive = hive),
                instant(this::startWatchingTip),
                waitMs(TIP_WATCH_MS),
                instant(timer::reset),
                waitUntil(() -> !tipDetector.isStillUp() || timer.milliseconds() > TIP_WATCH_EXTRA_MS),
                instant(this::finishFirstTipCheck)
        );
    }

    private void finishFirstTipCheck() {
        watchingTip = false;
        currentTargetHive = null;
        firstTipMissed = tipDetector.isStillUp();
        String result = firstTipMissed ? "NOT tipped, going back" : tipDetector.isSeen() ? "tipped" : "could not see, continuing";
        firstTipStatus = result + " (" + tipDetector.describe() + ")";
    }

    private void startWatchingTip() {
        tipDetector.reset();
        watchingTip = true;
    }

    public Command waitForArrival() {
        return sequential(
                instant(timer::reset),
                waitUntil(() -> hasArrived() || timer.milliseconds() > ARRIVE_TIMEOUT_MS)
        );
    }

    private boolean hasArrived() {
        return follower.distanceToEndpoint() < SETTLE_DISTANCE_IN
                && follower.velocity().linSpeed() < ARRIVE_MAX_SPEED;
    }

    private boolean headingSettled() {
        Path path = follower.currentPath();
        if (path == null) return true;
        double error = path.heading(1) - follower.pose().heading();
        return Math.abs(Math.toDegrees(Math.atan2(Math.sin(error), Math.cos(error)))) < HEADING_SETTLE_DEG;
    }

    public boolean isSettling() {
        return settling && currentTargetHive != null;
    }

    private String describeHiveCheck() {
        StringBuilder tags = new StringBuilder();
        for (Limelight.TagObservation tag : autoAim.limelight.getTagObservations()) {
            tags.append(tag.id).append(" ");
        }
        Pose robot = follower.pose();
        return String.format(Locale.US, "%s, wanted %s, tags seen [%s], x %.1f y %.1f heading %.1f, %.1f in from spot",
                tipDetector.isSeen() ? "detected" : "NOT detected",
                currentTargetHive == null ? "none" : currentTargetHive.name,
                tags.toString().trim(),
                robot.x(), robot.y(), Math.toDegrees(robot.heading()),
                follower.distanceToEndpoint());
    }

    public void setBaseVelocity(double velocity) {
        baseVelocityOverride = velocity;
    }

    public void clearBaseVelocity() {
        baseVelocityOverride = null;
    }

    public double baseVelocity() {
        return baseVelocityOverride != null ? baseVelocityOverride : SHOT_FLYWHEEL_VELOCITY;
    }

    public void openGate() {
        if (NECTAR_GATE_ONLY) {
            outtake.fireNectar();
        } else {
            outtake.fire();
        }
        gateOpen = true;
        gateTimer.reset();
    }

    public void closeGate() {
        outtake.close();
        gateOpen = false;
    }

    public double targetVelocity() {
        if (!RAMP_ENABLED || !gateOpen) return baseVelocity();
        double msIntoRamp = gateTimer.milliseconds() - RAMP_START_MS;
        if (msIntoRamp <= 0) return baseVelocity();
        double fraction = 1;
        if (RAMP_DURATION_MS > 0) {
            fraction = Math.min(1, msIntoRamp / RAMP_DURATION_MS);
        }
        return baseVelocity() + RAMP_AMOUNT * fraction;
    }

    public void update() {
        outtake.flywheel.setVelocity(targetVelocity());
        outtake.flywheel.update();
        if (watchingTip) tipDetector.sample(currentTargetHive);
    }

    public double currentVelocity(){return outtake.flywheel.getAverageVelocity();}
    public double getRightVelocity(){return outtake.flywheel.getRightVelocity();}
    public double getLeftVelocity(){return outtake.flywheel.getLeftVelocity();}
}
