package org.firstinspires.ftc.teamcode.subsystems.Drive;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;

public final class DriveConstants {
    public static final String FRONT_LEFT_NAME = "fl";
    public static final String FRONT_RIGHT_NAME = "fr";
    public static final String BACK_LEFT_NAME = "bl";
    public static final String BACK_RIGHT_NAME = "br";
    public static final DcMotor.Direction MOTOR_DIRECTION = DcMotor.Direction.REVERSE;

    public static final String PINPOINT_NAME = "pinpoint";
    public static final double X_POD_OFFSET = 0.0;
    public static final double Y_POD_OFFSET = 0.0;
    public static final GoBildaPinpointDriver.EncoderDirection X_POD_DIRECTION = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    public static final GoBildaPinpointDriver.EncoderDirection Y_POD_DIRECTION = GoBildaPinpointDriver.EncoderDirection.FORWARD;

    public static final double NORMAL_SPEED = 0.6;
    public static final double BOOST_SPEED = 1.0;
    public static final double BOOST_TRIGGER_THRESHOLD = 0.5;
    public static final double DEADBAND = 0.05;

    //TODO tune this bs
    public static final double TURN_KP = 0.02;
    public static final double TURN_KD = 0.0015;
    public static final double TURN_TOLERANCE = 1.0;
    public static final double MAX_TURN_POWER = 0.5;
    public static final double MIN_POWER = 0.1;
    public static final double HEADING_HOLD_DELAY = 0.25;

    public static final double DRIVE_KP = 0.04;
    public static final double AUTO_SPEED = 0.4;
    public static final double AUTO_TIMEOUT = 8.0;
    public static final double POSITION_TOLERANCE = 1.0;
    public static final double HEADING_TOLERANCE = 2.0;
}