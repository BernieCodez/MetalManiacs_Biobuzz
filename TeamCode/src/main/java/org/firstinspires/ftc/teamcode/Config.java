package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import java.util.Set;

@Configurable
public class Config {
    public static final boolean DEBUG = false; //set to false during comp for faster loop times
////////////////////////////////////////////////////////////////////////////////////////////////////
//                                       DRIVE TRAIN                                              //
////////////////////////////////////////////////////////////////////////////////////////////////////
    public static final String FRONT_LEFT_WHEEL = "frontLeft";
    public static final String FRONT_RIGHT_WHEEL = "frontRight";
    public static final String BACK_LEFT_WHEEL = "backLeft";
    public static final String BACK_RIGHT_WHEEL = "backRight";



////////////////////////////////////////////////////////////////////////////////////////////////////
//                                     INTAKE/TRANSFER                                            //
    ////////////////////////////////////////////////////////////////////////////////////////////////////
    public static final String INTAKE_TRANSFER = "intakeTransfer";
    public static final String INTAKE_TRANSFER2 = "intakeTransfer2";

    public static final double MAX_INTAKE_TRANSFER_POWER = 1; //Will adjust this later
    public static final double RAMP_RATE = 3; //how agressive intake should ramp: higher val = more agro | lower val = less agro
    public static final String POLLEN_GATE = "pollenGate";
    public static final double POLLEN_GATE_OPEN = 0.55;
    public static final double POLLEN_GATE_CLOSE = 0.85;
    public static final String NECTAR_GATE = "nectarGate";
    public static final double NECTAR_GATE_OPEN = 0.30;
    public static final double NECTAR_GATE_CLOSE = 0.57;
    public static final String COLOR_SENSOR = "sensorColor";
    public enum Element{RED_NECTAR, BLUE_NECTAR, POLLEN, NONE};


////////////////////////////////////////////////////////////////////////////////////////////////////
//                                        FLYWHEELS                                               //
    ////////////////////////////////////////////////////////////////////////////////////////////////////
    public static final String LEFT_FLYWHEEL = "leftFlywheel";
    public static final String RIGHT_FLYWHEEL = "rightFlywheel";

    //PIDF for flywheels
    public static double FLYWHEEL_SHOOTING_KP = 50; // OG = 85
    public static double FLYWHEEL_STARTUP_KP = 10; //was 1

    public static double FLYWHEEL_KI = 0.0;
    public static double FLYWHEEL_KD = 2;
    public static double FLYWHEEL_KF = 18;//OG is 16.5

    public static final double FLYWHEEL_VELOCITY_TOLERANCE = 20;
    //Slope calculator
    public static final double FLYWHEEL_DISTANCE_SLOPE = 4.1;
    public static final double FLYWHEEL_DISTANCE_INTERCEPT = 926.886;

    public static final double FLYWHEEL_RAMP_RATE = 5000; //larger val = more aggressive startup ramp | was 5000

////////////////////////////////////////////////////////////////////////////////////////////////////
//                                        AUTOAIM                                                 //
    ////////////////////////////////////////////////////////////////////////////////////////////////////

    public static final boolean TUNING_ENABLED = true; //values from tuners get copied over

    //PIDF for position turret
    public static final double AUTOAIM_P = 0.015; //make lower if robot is not spinning fast enough, make higher if robot is spinning too fast and overshooting
    public static final double AUTOAIM_MAX_ROTATION_SPEED = 1; //0-1 1 is max
    public static final double AUTOAIM_DEADBAND = 0.1;
    public static final double AUTOAIM_TX_OFFSET = 0;


////////////////////////////////////////////////////////////////////////////////////////////////////
//                                      FLOWER WEDGE                                              //
    ////////////////////////////////////////////////////////////////////////////////////////////////////
    public static final String RIGHT_WEDGE = "rightWedge";
    public static final String LEFT_WEDGE = "leftWedge";
    public static final double RIGHT_WEDGE_UP = 0.15;
    public static final double RIGHT_WEDGE_DOWN = 0.6;
    public static final double LEFT_WEDGE_UP = 0.57;
    public static final double LEFT_WEDGE_DOWN = 0.11;

////////////////////////////////////////////////////////////////////////////////////////////////////
//                                      LOCALIZATION                                              //
    ////////////////////////////////////////////////////////////////////////////////////////////////////
    public static final String PINPOINT = "pinpoint";
    public static final String LIMELIGHT = "limelight";
    public static final double RESULT_TIMEOUT_MS = 500;//for limelight

    public static final Pose LOCALIZATION_RESET_POSITION = new Pose(128, 13, Math.toRadians(90));

////////////////////////////////////////////////////////////////////////////////////////////////////
//                                       HIVE POSES                                               //
////////////////////////////////////////////////////////////////////////////////////////////////////
    //GOAL POSITIONS FOR AUTO AIM

    public static final double HIVE_BOUNDARY = 72;
    public static Alliance currentAlliance = org.firstinspires.ftc.teamcode.util.PrematchSetup.loadAlliance();//default to an alliance to avoid null exception errors

    public enum Alliance {
        RED(
                new Hive(//opposite audience side
                        "RED TOP",
                        new Pose(57, 87),
                        Set.of(30, 31, 32, 33),
                        Set.of(31, 32)

                ),
                new Hive(//audience side
                        "RED BOTTOM",
                        new Pose(57, 57),
                        Set.of(34, 35, 36, 37),
                        Set.of(35, 36)

                )


        ),

        BLUE(
                new Hive(//opposite audience side
                        "BLUE TOP",
                        new Pose(87, 87),
                        Set.of(42, 43, 44, 45),
                        Set.of(43, 44)
                ),
                new Hive(//audience side
                        "BLUE BOTTOM",
                        new Pose(87, 57),
                        Set.of(38, 39, 40, 41),
                        Set.of(39, 40)
                )
        );

        public final Hive TOP;
        public final Hive BOTTOM;

        Alliance(Hive top, Hive bottom) {
            this.TOP = top;
            this.BOTTOM = bottom;
        }

        public static class Hive {
            public final String name;
            public final Pose pose;
            public final Set<Integer> allTagIds;
            public final Set<Integer> middleTagIds;

            Hive(String name, Pose pose, Set<Integer> allTagIds, Set<Integer> middleTagIds) {
                this.name = name;
                this.pose = pose;
                this.allTagIds = allTagIds;
                this.middleTagIds = middleTagIds;

            }
        }
    }

////////////////////////////////////////////////////////////////////////////////////////////////////
//                                        GROUPINGS                                               //
    ////////////////////////////////////////////////////////////////////////////////////////////////////
    public static final String PUSHBOT_ARM = "pushbotArm";
    public static final String[] MOTORS = {
            INTAKE_TRANSFER,
            INTAKE_TRANSFER2,
            RIGHT_FLYWHEEL,
            LEFT_FLYWHEEL,
            FRONT_LEFT_WHEEL,
            FRONT_RIGHT_WHEEL,
            BACK_LEFT_WHEEL,
            BACK_RIGHT_WHEEL,
            PUSHBOT_ARM

    };

    public static final String[] SERVOS = {
            POLLEN_GATE,
            NECTAR_GATE,
            RIGHT_WEDGE,
            LEFT_WEDGE
    };
}