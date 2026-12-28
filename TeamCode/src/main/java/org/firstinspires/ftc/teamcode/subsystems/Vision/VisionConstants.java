package org.firstinspires.ftc.teamcode.subsystems.Vision;

public final class VisionConstants {
    public static final String LIMELIGHT_NAME = "limelight";
    public static final int APRILTAG_PIPELINE = 0;
    public static final long MAX_STALENESS_MS = 100;

    public static final int[] RED_CLUSTERS = {30, 34};
    public static final int[] BLUE_CLUSTERS = {38, 42};
    public static final double[] TAG_OFFSETS = {-6.5, -2.75, 2.75, 6.5};

    public static final double DEFAULT_DISTANCE = 72;
    public static final double AIM_TOLERANCE = 2.0;
}