package org.firstinspires.ftc.teamcode.subsystems.Drive;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.Battery;

public class DriveSubsystem {
    public static final double NORMAL_SPEED = 0.6;
    public static final double BOOST_SPEED = 1.0;
    public static final double BOOST_TRIGGER_THRESHOLD = 0.5;

    private final HardwareMap hardwareMap;

    private static DriveSubsystem instance;
    private final Gamepad gamepad1;
    public DcMotor frontLeft;
    public DcMotor frontRight;
    public DcMotor backLeft;
    public DcMotor backRight;

    private IMU imu;

    private final ElapsedTime turnTimer = new ElapsedTime();
    private boolean turning = false;
    private double targetHeading = 0;
    private boolean previousB = false;

    private boolean fieldCentric = DriveConstants.FIELD_CENTRIC_DEFAULT;
    private boolean previousBack = false;
    private boolean previousStart = false;

    private DriveSubsystem(HardwareMap hardwareMap, Gamepad gamepad1) {
        this.hardwareMap = hardwareMap;
        this.gamepad1 = gamepad1;
    }

    public static DriveSubsystem getInstance(HardwareMap hardwareMap, Gamepad gamepad1) {
        instance = new DriveSubsystem(hardwareMap, gamepad1);
        return instance;
    }

    public void init() {
        frontLeft = hardwareMap.get(DcMotor.class, DriveConstants.FRONT_LEFT_NAME);
        frontRight = hardwareMap.get(DcMotor.class, DriveConstants.FRONT_RIGHT_NAME);
        backLeft = hardwareMap.get(DcMotor.class, DriveConstants.BACK_LEFT_NAME);
        backRight = hardwareMap.get(DcMotor.class, DriveConstants.BACK_RIGHT_NAME);

        frontLeft.setDirection(DriveConstants.FRONT_LEFT_DIRECTION);
        backLeft.setDirection(DriveConstants.BACK_LEFT_DIRECTION);
        frontRight.setDirection(DriveConstants.FRONT_RIGHT_DIRECTION);
        backRight.setDirection(DriveConstants.BACK_RIGHT_DIRECTION);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        imu = hardwareMap.get(IMU.class, DriveConstants.IMU_NAME);
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                DriveConstants.HUB_LOGO_DIRECTION,
                DriveConstants.HUB_USB_DIRECTION)));
        imu.resetYaw();
    }

    public void drive() {
        handleFieldCentricButtons();

        boolean b = gamepad1.b;
        if (b && !previousB) {
            if (turning) {
                cancelTurn();
            } else {
                startTurnAround();
            }
        }
        previousB = b;

        if (turning) {
            if (Math.abs(gamepad1.right_stick_x) >= DriveConstants.DEADBAND) {
                cancelTurn();
            } else {
                driveFromSticks(updateTurn());
                return;
            }
        }

        driveFromSticks(-deadband(gamepad1.right_stick_x) * getSpeedMultiplier());
    }

    public void driveWithTurn(double turn) {
        handleFieldCentricButtons();
        cancelTurn();
        previousB = gamepad1.b;

        driveFromSticks(turn);
    }

    private void driveFromSticks(double turn) {
        double speed = getSpeedMultiplier();
        double forward = deadband(gamepad1.left_stick_y) * speed;
        double strafe = -deadband(gamepad1.left_stick_x) * speed;

        if (fieldCentric) {
            double heading = Math.toRadians(getYaw()) * DriveConstants.FIELD_CENTRIC_DIRECTION;
            double cos = Math.cos(heading);
            double sin = Math.sin(heading);

            double rotatedForward = forward * cos - strafe * sin;
            double rotatedStrafe = forward * sin + strafe * cos;

            forward = rotatedForward;
            strafe = rotatedStrafe;
        }

        drive(forward, strafe, turn);
    }

    public boolean isBoosting() {
        return gamepad1.left_trigger > BOOST_TRIGGER_THRESHOLD;
    }

    public double getSpeedMultiplier() {
        return isBoosting() ? BOOST_SPEED : NORMAL_SPEED;
    }

    private void handleFieldCentricButtons() {
        boolean back = gamepad1.back;
        if (back && !previousBack) {
            resetHeading();
        }
        previousBack = back;

        boolean start = gamepad1.start;
        if (start && !previousStart) {
            fieldCentric = !fieldCentric;
        }
        previousStart = start;
    }

    public void resetHeading() {
        cancelTurn();
        imu.resetYaw();
    }

    public void setFieldCentric(boolean enabled) {
        fieldCentric = enabled;
    }

    public boolean isFieldCentric() {
        return fieldCentric;
    }

    public void startTurnAround() {
        targetHeading = AngleUnit.normalizeDegrees(getYaw() + 180);
        turnTimer.reset();
        turning = true;
    }

    public void cancelTurn() {
        turning = false;
    }

    public boolean isTurning() {
        return turning;
    }

    public double getHeadingError() {
        return AngleUnit.normalizeDegrees(targetHeading - getYaw());
    }

    private double updateTurn() {
        double error = getHeadingError();

        if (Math.abs(error) <= DriveConstants.TURN_TOLERANCE_DEGREES
                || turnTimer.seconds() >= DriveConstants.TURN_TIMEOUT_SECONDS) {
            turning = false;
            return 0;
        }

        double magnitude = Math.abs(error * DriveConstants.TURN_KP);
        magnitude = Math.max(DriveConstants.TURN_MIN_POWER, Math.min(DriveConstants.TURN_MAX_POWER, magnitude));

        return Math.signum(error) * magnitude * DriveConstants.TURN_DIRECTION;
    }

    public double getYaw() {
        return imu.getRobotYawPitchRollAngles()
                .getYaw(AngleUnit.DEGREES);
    }

    public void drive(double forward, double strafe, double turn) {
        double fl = forward + strafe + turn;
        double bl = forward - strafe + turn;
        double fr = forward - strafe - turn;
        double br = forward + strafe - turn;

        double max = Math.max(1.0,
                Math.max(Math.max(Math.abs(fl), Math.abs(bl)),
                        Math.max(Math.abs(fr), Math.abs(br))));

        frontLeft.setPower(batteryLimit(fl / max));
        backLeft.setPower(batteryLimit(bl / max));
        frontRight.setPower(batteryLimit(fr / max));
        backRight.setPower(batteryLimit(br / max));
    }

    public void stop() {
        cancelTurn();
        drive(0, 0, 0);
    }

    private double deadband(double value) {
        return Math.abs(value) < DriveConstants.DEADBAND ? 0 : value;
    }

    private double batteryLimit(double power) {
        Battery battery = Battery.get();
        return battery == null ? power : battery.limit(power);
    }
}