
package org.firstinspires.ftc.teamcode.test.localization;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class LocalizationTuner {

    // MASTER SETTINGS

    public static boolean ENABLED = true;

    // Keep false until we validate against Pinpoint.
    public static boolean ENABLE_POSE_CORRECTION = false;

    // Print individual tag estimates.
    public static boolean DEBUG_TAGS = true;


    // LIMELIGHT TRANSFORM

    // Limelight target-space position is reported in meters.
    public static double POSITION_SCALE = 39.3700787;

    // Adjust these if the SDK's Euler-angle mapping requires it.
    public static double ROLL_SIGN = 1.0;
    public static double PITCH_SIGN = 1.0;
    public static double YAW_SIGN = 1.0;

    // Additional rotational offsets, degrees.
    public static double ROLL_OFFSET = 0.0;
    public static double PITCH_OFFSET = 0.0;
    public static double YAW_OFFSET = 0.0;


    // TAG GEOMETRY

    public static double HIVE_TILT_DEGREES = 30.0;

    // Additional tag orientation correction.
    public static double TAG_HEADING_OFFSET = 0.0;

    // Multiplier for opposite-side tag orientation.
    public static double OPPOSITE_HEADING_SIGN = 1.0;


    // OBSERVATION FILTERING

    public static double MAX_RESULT_AGE_MS = 500.0;

    public static double MIN_TARGET_AREA = 0.05;

    // Maximum allowed disagreement between tag estimates.
    public static double MAX_TAG_POSITION_ERROR = 8.0;
    public static double MAX_TAG_HEADING_ERROR = 20.0;

    // Maximum distance from Pinpoint estimate when selecting a
    // hive configuration.
    public static double MAX_ODOMETRY_POSITION_ERROR = 36.0;
    public static double MAX_ODOMETRY_HEADING_ERROR = 90.0;


    // POSE CORRECTION

    // 0 = no correction, 1 = full correction.
    public static double POSITION_BLEND = 0.15;
    public static double HEADING_BLEND = 0.15;

    public static int MIN_TAGS_FOR_CORRECTION = 2;

    // Never apply a large sudden correction.
    public static double MAX_CORRECTION_DISTANCE = 6.0;
    public static double MAX_CORRECTION_HEADING = 15.0;


    // FRAME PROCESSING

    public static double MIN_UPDATE_INTERVAL_MS = 75.0;

    private LocalizationTuner() {}
}
