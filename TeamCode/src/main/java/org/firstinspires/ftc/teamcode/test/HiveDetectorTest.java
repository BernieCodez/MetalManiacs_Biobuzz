package org.firstinspires.ftc.teamcode.test;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.controllers.TipDetector;
import org.firstinspires.ftc.teamcode.hardware.Limelight;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.RumbleGamepad;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.Config.*;

@TeleOp(name = "Hive Detector Test", group = "A - Test")
public class HiveDetectorTest extends OpMode {
    private static final double INPUT_EXPONENT = 3;
    private static final double CENTERED_DEG = 2;

    private static final Alliance.Hive[] HIVES = {
            Alliance.BLUE.TOP,
            Alliance.BLUE.BOTTOM,
            Alliance.RED.TOP,
            Alliance.RED.BOTTOM
    };

    private static final long HOLD_MS = 500;
    private final long[] lastSeenMs = new long[HIVES.length];
    private final double[] lastFaceRatio = new double[HIVES.length];

    private Follower follower;
    private Limelight limelight;
    private RumbleGamepad driver;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        limelight = new Limelight(hardwareMap);
        driver = new RumbleGamepad(gamepad1);
    }

    @Override
    public void init_loop() {
        showHives();
    }

    @Override
    public void loop() {
        driver.update();
        follower.update();
        ManualDrive.driveOrHold(follower, new DrivePowers(
                RumbleGamepad.exponentialInput(driver.leftY(), INPUT_EXPONENT),
                RumbleGamepad.exponentialInput(-driver.leftX(), INPUT_EXPONENT),
                RumbleGamepad.exponentialInput(-driver.rightX(), INPUT_EXPONENT)
        ));
        showHives();
    }

    @Override
    public void stop() {
        if (limelight != null) limelight.stop();
    }

    private void showHives() {
        limelight.update(null);
        boolean fresh = limelight.hasValidResult() && limelight.getResultStalenessMs() < RESULT_TIMEOUT_MS;
        List<Limelight.TagObservation> tags = fresh ? limelight.getTagObservations() : new ArrayList<>();

        Alliance.Hive mainHive = null;
        double mainArea = 0;
        List<String> lines = new ArrayList<>();

        for (int i = 0; i < HIVES.length; i++) {
            Alliance.Hive hive = HIVES[i];
            List<Integer> ids = new ArrayList<>();
            double area = 0;
            for (Limelight.TagObservation tag : tags) {
                if (!hive.allTagIds.contains(tag.id)) continue;
                ids.add(tag.id);
                area += tag.targetArea;
            }
            if (!ids.isEmpty()) {
                lastSeenMs[i] = System.currentTimeMillis();
                lastFaceRatio[i] = limelight.getFaceRatio(hive);
            }
            boolean recentlySeen = System.currentTimeMillis() - lastSeenMs[i] < HOLD_MS;
            if (recentlySeen && (mainHive == null || area > mainArea)) {
                mainHive = hive;
                mainArea = area;
            }
            lines.add(hive.name + ": " + (!recentlySeen ? "no" : "YES  tags " + ids + "  " + describeOffset(hive)
                    + String.format(Locale.US, "  face %.2f %s", lastFaceRatio[i], lastFaceRatio[i] > TipDetector.UP_FACE_RATIO ? "UP" : "DOWN")));
        }

        telemetry.addData("ROBOT SEES", mainHive == null ? "NO HIVE" : mainHive.name);
        telemetry.addLine("");
        for (String line : lines) telemetry.addLine(line);
        telemetry.addLine("");
        telemetry.addData("Limelight", fresh ? "working, tags in view: " + tags.size() : "no tags or no data");
        telemetry.update();
    }

    private String describeOffset(Alliance.Hive hive) {
        double tx = limelight.getBestTX(hive);
        if (Double.isNaN(tx)) return "need both middle tags for tx";
        String side = Math.abs(tx) <= CENTERED_DEG ? "centered" : tx > 0 ? "right in camera" : "left in camera";
        return String.format(Locale.US, "tx %.1f (%s)", tx, side);
    }
}
