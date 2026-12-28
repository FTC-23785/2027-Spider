package org.firstinspires.ftc.teamcode.subsystems.Shooter;

import com.qualcomm.robotcore.hardware.DcMotor;

public final class FlywheelConstants {
    public static final String FLYWHEEL_NAME = "flywheel";
    public static final DcMotor.Direction MOTOR_DIRECTION = DcMotor.Direction.FORWARD;
//for equation, big exponent to small(left to right)
    public static final double[] SPEED_EQUATION = {1085};

    public static final double TOLERANCE = 30;

    //TODO tune this PID bs
    public static final double kP = 40;
    public static final double kI = 1;
    public static final double kD = 0;
    public static final double kF = 20;

    public static final double TUNER_START_SPEED = 1085;
    public static final double TUNER_STEP_UP = 10;
    public static final double TUNER_STEP_DOWN = 5;
}