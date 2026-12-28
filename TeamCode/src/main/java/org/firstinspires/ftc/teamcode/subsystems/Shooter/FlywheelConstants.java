package org.firstinspires.ftc.teamcode.subsystems.Shooter;

import com.qualcomm.robotcore.hardware.DcMotor;

public final class FlywheelConstants {
    public static final String FLYWHEEL_NAME = "flywheel";
    public static final DcMotor.Direction MOTOR_DIRECTION = DcMotor.Direction.FORWARD;

    public static final double[] DISTANCES = {24, 48, 72, 96, 120};
    public static final double[] SPEEDS = {1085, 1085, 1085, 1085, 1085};
    public static final double TOLERANCE = 30;

    //TODO tune this PID bs
    public static final double kP = 8;
    public static final double kI = 0;
    public static final double kD = 0;
    public static final double kF = 20;

    public static final double TUNER_START_SPEED = 1085;
    public static final double TUNER_STEP = 25;
}