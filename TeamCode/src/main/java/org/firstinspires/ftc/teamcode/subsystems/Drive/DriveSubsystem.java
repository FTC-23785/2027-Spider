package org.firstinspires.ftc.teamcode.subsystems.Drive;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class DriveSubsystem {
    public static final double NORMAL_SPEED = 0.6;
    public static final double BOOST_SPEED = 1.0;
    public static final double BOOST_TRIGGER_THRESHOLD = 0.5;
    //tune ts (up for drifting, down for relax)
    public static final double HEADING_HOLD_KP = 0.02;
    public static final double HEADING_HOLD_MAX_POWER = 0.3;
    public static final double HEADING_HOLD_TOLERANCE_DEGREES = 0.5;
    public static final double HEADING_HOLD_DELAY_SECONDS = 0.25;

    private final HardwareMap hardwareMap;

    private static DriveSubsystem instance;
    private final Gamepad gamepad1;
    public DcMotor frontLeft;
    public DcMotor frontRight;
    public DcMotor backLeft;
    public DcMotor backRight;

    private IMU imu;

    private final ElapsedTime turnTimer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();
    private boolean settling = false;
    private boolean turning = false;
    private double targetHeading = 0;
    private boolean previousB = false;

    private final boolean fieldCentric = DriveConstants.FIELD_CENTRIC_DEFAULT;
    private boolean previousY = false;

    private final ElapsedTime turnReleaseTimer = new ElapsedTime();
    private boolean holdingHeading = false;
    private double holdHeading = 0;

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

        driveFromSticks(applyHeadingHold(-deadband(gamepad1.right_stick_x) * getSpeedMultiplier()));
    }

    public void driveWithTurn(double turn) {
        cancelTurn();
        handleFieldCentricButtons();
        previousB = gamepad1.b;
        holdingHeading = false;
        turnReleaseTimer.reset();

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

    private double applyHeadingHold(double turn) {
        if (turn != 0) {
            holdingHeading = false;
            turnReleaseTimer.reset();
            return turn;
        }

        boolean translating = deadband(gamepad1.left_stick_y) != 0 || deadband(gamepad1.left_stick_x) != 0;
        if (!translating) {
            holdingHeading = false;
            return 0;
        }

        if (!holdingHeading) {
            if (turnReleaseTimer.seconds() < HEADING_HOLD_DELAY_SECONDS) {
                return 0;
            }
            holdHeading = getYaw();
            holdingHeading = true;
        }

        double error = AngleUnit.normalizeDegrees(holdHeading - getYaw());
        if (Math.abs(error) <= HEADING_HOLD_TOLERANCE_DEGREES) {
            return 0;
        }

        double correction = error * HEADING_HOLD_KP * DriveConstants.TURN_DIRECTION;
        return Math.max(-HEADING_HOLD_MAX_POWER, Math.min(HEADING_HOLD_MAX_POWER, correction));
    }

    public boolean isBoosting() {
        return gamepad1.left_trigger > BOOST_TRIGGER_THRESHOLD;
    }

    public double getSpeedMultiplier() {
        return isBoosting() ? BOOST_SPEED : NORMAL_SPEED;
    }

    private void handleFieldCentricButtons() {
        boolean y = gamepad1.y;
        if (y && !previousY) {
            resetHeading();
        }
        previousY = y;
    }

    public void resetHeading() {
        cancelTurn();
        imu.resetYaw();
        holdingHeading = false;
    }

    public void startTurnAround() {
        targetHeading = AngleUnit.normalizeDegrees(getYaw() + 180);
        turnTimer.reset();
        turning = true;
        settling = false;
        holdingHeading = false;
    }

    public void cancelTurn() {
        turning = false;
    }

    public double getHeadingError() {
        return AngleUnit.normalizeDegrees(targetHeading - getYaw());
    }

    private double updateTurn() {
        if (turnTimer.seconds() >= DriveConstants.TURN_TIMEOUT_SECONDS) {
            turning = false;
            return 0;
        }

        double error = getHeadingError();

        if (Math.abs(error) <= DriveConstants.TURN_TOLERANCE_DEGREES) {
            if (!settling) {
                settling = true;
                settleTimer.reset();
            }
            if (settleTimer.seconds() >= DriveConstants.TURN_SETTLE_SECONDS) {
                turning = false;
            }
            return 0;
        }
        settling = false;

        double output = error * DriveConstants.TURN_KP - getYawRate() * DriveConstants.TURN_KD;
        double magnitude = Math.max(DriveConstants.TURN_MIN_POWER,
                Math.min(DriveConstants.TURN_MAX_POWER, Math.abs(output)));

        return Math.signum(output) * magnitude * DriveConstants.TURN_DIRECTION;
    }

    public double getYaw() {
        return imu.getRobotYawPitchRollAngles()
                .getYaw(AngleUnit.DEGREES);
    }

    public double getYawRate() {
        return imu.getRobotAngularVelocity(AngleUnit.DEGREES).zRotationRate;
    }

    public void drive(double forward, double strafe, double turn) {
        double fl = forward + strafe + turn;
        double bl = forward - strafe + turn;
        double fr = forward - strafe - turn;
        double br = forward + strafe - turn;

        double max = Math.max(1.0,
                Math.max(Math.max(Math.abs(fl), Math.abs(bl)),
                        Math.max(Math.abs(fr), Math.abs(br))));

        frontLeft.setPower(fl / max);
        backLeft.setPower(bl / max);
        frontRight.setPower(fr / max);
        backRight.setPower(br / max);
    }
    //TODO use l207 for auto
    public void stop() {
        cancelTurn();
        drive(0, 0, 0);
    }

    private double deadband(double value) {
        return Math.abs(value) < DriveConstants.DEADBAND ? 0 : value;
    }
}