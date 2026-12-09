package org.firstinspires.ftc.teamcode.subsystems.Shooter;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public final class FlywheelConstants {

    public static final String FLYWHEEL_NAME = "flywheel";
    public static final DcMotorSimple.Direction MOTOR_DIRECTION =
            DcMotorSimple.Direction.REVERSE;

    public static final DcMotor.RunMode RUN_MODE = DcMotor.RunMode.RUN_USING_ENCODER;
    public static final DcMotor.ZeroPowerBehavior ZERO_POWER_BEHAVIOR =
            DcMotor.ZeroPowerBehavior.FLOAT;

    //TODO tune this PID bs
    public static final double kP = 8;
    public static final double kI = 0;
    public static final double kD = 0;
    public static final double kF = 20;

    public static final double SHOOT_VELOCITY_TPS = -1105.0;
    public static final double VELOCITY_TOLERANCE_TPS = 20.0;
}
