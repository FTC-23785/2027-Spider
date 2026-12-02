package org.firstinspires.ftc.teamcode.util;

public class Robot {
    private static Alliance alliance = Alliance.UNKNOWN;

    public static void setAlliance(Alliance color) {
        alliance = color;
    }

    public static Alliance getAlliance() {
        return alliance;
    }
}
