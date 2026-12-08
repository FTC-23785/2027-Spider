package org.firstinspires.ftc.teamcode.subsystems.Drive;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;

public final class DriveConstants {

    public static final String FRONT_LEFT_NAME = "fl";
    public static final String FRONT_RIGHT_NAME = "fr";
    public static final String BACK_LEFT_NAME = "bl";
    public static final String BACK_RIGHT_NAME = "br";

    public static final String IMU_NAME = "imu";
    public static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO_DIRECTION = RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
    public static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB_DIRECTION = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    public static final boolean FIELD_CENTRIC_DEFAULT = true;
    public static final double FIELD_CENTRIC_DIRECTION = 1.0;

    //TODO tune this bs
    public static final double TURN_KP = 0.008;
    public static final double TURN_MIN_POWER = 0.15;
    public static final double TURN_MAX_POWER = 0.7;
    public static final double TURN_TOLERANCE_DEGREES = 2.0;
    public static final double TURN_TIMEOUT_SECONDS = 1.5;
    public static final double TURN_DIRECTION = 1.0;
    public static final double HEADING_HOLD_KP = 0.02;
    public static final DcMotor.Direction FRONT_LEFT_DIRECTION = DcMotor.Direction.FORWARD;
    public static final DcMotor.Direction BACK_LEFT_DIRECTION = DcMotor.Direction.FORWARD;
    public static final DcMotor.Direction FRONT_RIGHT_DIRECTION = DcMotor.Direction.FORWARD;
    public static final DcMotor.Direction BACK_RIGHT_DIRECTION = DcMotor.Direction.FORWARD;
    public static final double DEADBAND = 0.05;
}