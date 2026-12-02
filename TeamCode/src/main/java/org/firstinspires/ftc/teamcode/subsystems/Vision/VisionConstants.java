package org.firstinspires.ftc.teamcode.subsystems.Vision;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public class VisionConstants {
    public static final String LIMELIGHT_NAME = "limelight";
//TODO make sure this pipeline is right
    public static final int APRILTAG_PIPELINE = 0;

    public static final int POLL_RATE_HZ = 100;

    public static final long MAX_STALENESS_MS = 100;
//TODO get actual IDs along with l21 and l23--> go in order it's important
    public static final int FIRST_HIVE_TAG = 30;
    public static final int LAST_HIVE_TAG = 45;
    public static final int TAGS_PER_CLUSTER = 4;
//TODO put all the tag IDs in limelight.local
    public static final List<Integer> RED_CLUSTERS =
            Collections.unmodifiableList(Arrays.asList(30, 34));
    public static final List<Integer> BLUE_CLUSTERS =
            Collections.unmodifiableList(Arrays.asList(38, 42));

    public static final double[] TAG_OFFSETS_IN = {-6.5, -2.75, 2.75, 6.5};

    public static final long ROW_MEMORY_MS = 500;
//TODO get the right height of the hive
    public static final double UP_CELL_MIN_HEIGHT_IN = 42.0;

    public static final double ALIGN_KP = 0.02;

    public static final double ALIGN_MIN_POWER = 0.06;
//TODO raise l35 if robot stops short--> lower is stops far ykyk
    public static final double ALIGN_MAX_POWER = 0.4;

    public static final double ALIGN_TOLERANCE_DEG = 1.0;
//TODO if turns the wrong way flip l39 to -1.0
    public static final double ALIGN_DIRECTION = 1.0;
}