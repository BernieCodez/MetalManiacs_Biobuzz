package org.firstinspires.ftc.teamcode.controllers;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Config.Alliance;
import org.firstinspires.ftc.teamcode.hardware.Limelight;

public class TipDetector {
    public static final double UP_FACE_RATIO = 0.5;
    private static final double SAMPLE_INTERVAL_MS = 40;
    private static final double MAX_STALENESS_MS = 250;
    private static final int MIN_VOTES = 3;

    private final Limelight limelight;
    private final ElapsedTime sampleTimer = new ElapsedTime();
    private int seenVotes = 0;
    private int upVotes = 0;
    private int downVotes = 0;
    private int downStreak = 0;

    public TipDetector(Limelight limelight) {
        this.limelight = limelight;
    }

    public void reset() {
        seenVotes = 0;
        upVotes = 0;
        downVotes = 0;
        downStreak = 0;
        sampleTimer.reset();
    }

    public void sample(Alliance.Hive hive) {
        if (sampleTimer.milliseconds() < SAMPLE_INTERVAL_MS) return;
        sampleTimer.reset();
        if (limelight.getResultStalenessMs() > MAX_STALENESS_MS) return;
        if (!limelight.getBestTVisible(hive)) return;
        seenVotes++;
        double ratio = limelight.getFaceRatio(hive);
        if (Double.isNaN(ratio)) return;
        if (ratio > UP_FACE_RATIO) {
            upVotes++;
            downStreak = 0;
        } else {
            downVotes++;
            downStreak++;
        }
    }

    public boolean isSeen() {
        return seenVotes >= MIN_VOTES;
    }

    public boolean isStillUp() {
        return upVotes >= MIN_VOTES && upVotes > downVotes && downStreak < MIN_VOTES;
    }

    public String describe() {
        return "seen " + seenVotes + ", up " + upVotes + ", down " + downVotes;
    }
}
