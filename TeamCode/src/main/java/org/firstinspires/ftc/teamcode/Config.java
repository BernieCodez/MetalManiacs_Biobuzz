package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.util.PrematchSetup;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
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
    public static final double POLLEN_GATE_CLOSE = 0.87;
    public static final String NECTAR_GATE = "nectarGate";
    public static final double NECTAR_GATE_OPEN = 0.30;
    public static final double NECTAR_GATE_CLOSE = 0.62;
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
    public static double FLYWHEEL_KD = 10;//2
    public static double FLYWHEEL_KF = 15;//OG is 18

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

    public static final double RESULT_TIMEOUT_MS = 500;

    public static final Pose LOCALIZATION_RESET_POSITION =
            new Pose(128, 13, Math.toRadians(90));

    public static final double HIVE_BOUNDARY = 72;

    public static Alliance currentAlliance =
            PrematchSetup.loadAlliance();


////////////////////////////////////////////////////////////////////////////////////////////////////
//                                  GAME ELEMENT GEOMETRY                                         //
////////////////////////////////////////////////////////////////////////////////////////////////////

    //FIELD GEOMETRY
    public static final double FIELD_SIZE = 141.5;

    //HIVE GEOMETRY
    //height of the hinge axis above the field tiles
    public static final double HIVE_PIVOT_Z = 43.95;

    //distance from hinge axis to april tag cluster center
    public static final double HIVE_ARM_LENGTH = 15.6;

    //angle of the hinge to cluster line relative to horizontal
    public static final double HIVE_ARM_ANGLE_DEGREES = 30.0;

    //predicted horizontal and vertical offsets
    public static final double HIVE_HORIZONTAL_OFFSET =
            HIVE_ARM_LENGTH *
                    Math.cos(Math.toRadians(HIVE_ARM_ANGLE_DEGREES));

    public static final double HIVE_VERTICAL_OFFSET =
            HIVE_ARM_LENGTH *
                    Math.sin(Math.toRadians(HIVE_ARM_ANGLE_DEGREES));

    //heights of the two possible cell positions
    public static final double HIVE_TAG_Z_DOWN = HIVE_PIVOT_Z - HIVE_VERTICAL_OFFSET;

    public static final double HIVE_TAG_Z_UP = HIVE_PIVOT_Z + HIVE_VERTICAL_OFFSET;


    //hinge poses
    public static final double RED_HIVE_PIVOT_X = 57.77;
    public static final double RED_HIVE_PIVOT_Y = 70.75;

    public static final double BLUE_HIVE_PIVOT_X = 83.82;
    public static final double BLUE_HIVE_PIVOT_Y = 70.75;

    //HIVE STATE
    //stores which side of the hive is currently up
    public enum HiveState {

        //audience side cell is down
        AUDIENCE_DOWN,

        //opposite audience side cell is down
        OPPOSITE_DOWN
    }

    public enum HiveId {
        RED,
        BLUE
    }

    //identifies which end of the seesaw a tag cluster belongs to.
    public enum HiveSide {
        AUDIENCE,
        OPPOSITE
    }


    //APRILTAG CLUSTER GEOMETRY
    //tag offsets: -6.5- 2.75 center +2.75 +6.5
    public static final double TAG_OUTER_OFFSET = 6.5;
    public static final double TAG_INNER_OFFSET = 2.75;

    //their local x direction is defined from the tag-facing side, where ids ascend from left to right
    public static final boolean TAGS_FACE_DOWN = true; //all tags face downward


    //TAG FIELD POSITIONS
    //stores position and orientation of individual tags
    public static class TagGeometry {
        public final int id;
        public final double x;
        public final double y;
        public final double z;
        public final double tagXAxisHeadingRadians;
        public final HiveSide side;
        public final HiveId hive;

        public TagGeometry(
                int id,
                double x,
                double y,
                double z,
                double tagXAxisHeadingRadians,
                HiveSide side,
                HiveId hive
        ) {
            this.id = id;
            this.x = x;
            this.y = y;
            this.z = z;
            this.tagXAxisHeadingRadians = tagXAxisHeadingRadians;
            this.side = side;
            this.hive = hive;
        }
    }

    //does not depend on hive state
    public static class TagDefinition {
        public final int id;
        public final double x;
        public final double y;
        public final double tagXAxisHeadingRadians;
        public final HiveSide side;
        public final HiveId hive;

        public TagDefinition(
                int id,
                double x,
                double y,
                double tagXAxisHeadingRadians,
                HiveSide side,
                HiveId hive
        ) {
            this.id = id;
            this.x = x;
            this.y = y;
            this.tagXAxisHeadingRadians = tagXAxisHeadingRadians;
            this.side = side;
            this.hive = hive;
        }
    }

    private static final Map<Integer, TagDefinition> TAG_DEFINITIONS = createTagDefinitions();
    private static Map<Integer, TagDefinition> createTagDefinitions() {
        Map<Integer, TagDefinition> tags = new HashMap<>();

        // Red hive
        addTagCluster(
                tags, HiveId.RED, HiveSide.OPPOSITE,
                30, 57.77, 70.75 + 13.51, Math.PI
        );

        addTagCluster(
                tags, HiveId.RED, HiveSide.AUDIENCE,
                34, 57.77, 70.75 - 13.51, 0.0
        );

        // Blue hive
        addTagCluster(
                tags, HiveId.BLUE, HiveSide.AUDIENCE,
                38, 83.82, 70.75 - 13.51, 0.0
        );

        addTagCluster(
                tags, HiveId.BLUE, HiveSide.OPPOSITE,
                42, 83.82, 70.75 + 13.51, Math.PI
        );

        return Collections.unmodifiableMap(tags);
    }

    //     inits four april tags clusters to the geometry map.
    //     first tag id is always the lowest id number
    //
    //     xAxisHeading:
    //     0 radians means tag local +X points toward field +X
    //     PI radians means tag local +X points toward field -X
    private static void addTagCluster(
            Map<Integer, TagDefinition> tags,
            HiveId hive,
            HiveSide side,
            int firstTagId,
            double centerX,
            double centerY,
            double heading
    ) {
        double[] offsets = {-6.5, -2.75, 2.75, 6.5};

        for (int i = 0; i < offsets.length; i++) {
            double offset = offsets[i];

            // Rotate the local X offset into field coordinates.
            double x = centerX + offset * Math.cos(heading);
            double y = centerY + offset * Math.sin(heading);

            int id = firstTagId + i;

            tags.put(id, new TagDefinition(
                    id,
                    x,
                    y,
                    heading,
                    side,
                    hive
            ));
        }
    }


    //STATE DEPENDENT TAG GEOMETRY

    //calculates the height of a tag based on its cluster side and the current seesaw state
    public static double getTagHeight(HiveSide side, HiveState state) {
        boolean isDown =
                (side == HiveSide.AUDIENCE
                        && state == HiveState.AUDIENCE_DOWN)
                        || (side == HiveSide.OPPOSITE
                        && state == HiveState.OPPOSITE_DOWN);

        return isDown ? HIVE_TAG_Z_DOWN : HIVE_TAG_Z_UP;
    }


    //returns the geometry of an individual tag for a specific seesaw state
    //returns null if the ID is not in our field map.
    public static TagGeometry getTagGeometry(
            int id,
            HiveState redState,
            HiveState blueState
    ) {
        TagDefinition definition = TAG_DEFINITIONS.get(id);

        if (definition == null) {
            return null;
        }

        HiveState state = definition.hive == HiveId.RED
                ? redState
                : blueState;

        return new TagGeometry(
                definition.id,
                definition.x,
                definition.y,
                getTagHeight(definition.side, state),
                definition.tagXAxisHeadingRadians,
                definition.side,
                definition.hive
        );
    }


    //returns the complete AprilTag field map for a given state.
    public static List<TagGeometry> getAllTagGeometry(
            HiveState redState,
            HiveState blueState
    ) {
        List<TagGeometry> geometry = new ArrayList<>();

        for (int id : TAG_DEFINITIONS.keySet()) {
            TagGeometry tag = getTagGeometry(id, redState, blueState);

            if (tag != null) {
                geometry.add(tag);
            }
        }

        return geometry;
    }

    //AUTO AIM / HIVE CONFIGURATION
    public enum Alliance {

        RED(
                new Hive(
                        "RED TOP",
                        new Pose(57, 87),
                        Set.of(30, 31, 32, 33),
                        Set.of(31, 32)
                ),

                new Hive(
                        "RED BOTTOM",
                        new Pose(57, 57),
                        Set.of(34, 35, 36, 37),
                        Set.of(35, 36)
                )
        ),

        BLUE(
                new Hive(
                        "BLUE TOP",
                        new Pose(87, 87),
                        Set.of(42, 43, 44, 45),
                        Set.of(43, 44)
                ),

                new Hive(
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

            //existing auto aim target position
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