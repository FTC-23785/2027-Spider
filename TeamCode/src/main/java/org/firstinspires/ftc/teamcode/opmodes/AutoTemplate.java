package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.Drive.DriveConstants;
import org.firstinspires.ftc.teamcode.subsystems.Intake.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.Indexer.IndexConstants;
import org.firstinspires.ftc.teamcode.subsystems.Shooter.FlywheelConstants;

@Autonomous(name = "AutoTemplate", group = "Auto")
public class AutoTemplate extends LinearOpMode {

    public static String IMU_NAME = "imu";
    public static RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIRECTION = RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
    public static RevHubOrientationOnRobot.UsbFacingDirection USB_DIRECTION = RevHubOrientationOnRobot.UsbFacingDirection.UP;

    public static double MAX_INCHES_PER_SECOND = 50.0;
    public static double STRAFE_MULTIPLIER = 0.8;
    public static double RAMP_SECONDS = 0.25;

    public static double HEADING_KP = 0.02;
    public static double TURN_KP = 0.015;
    public static double TURN_MIN_POWER = 0.12;
    public static double TURN_TOLERANCE_DEGREES = 2.0;
    public static double TURN_TIMEOUT_SECONDS = 3.0;

    public static double FLYWHEEL_VELOCITY = 1500;
    public static double FLYWHEEL_TOLERANCE = 50;
    public static double FLYWHEEL_SPINUP_TIMEOUT = 2.0;

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;
    private DcMotor intakeMotor;
    private DcMotor indexMotor;
    private DcMotorEx flywheelMotor;
    private IMU imu;

    private final ElapsedTime timer = new ElapsedTime();
    private double targetHeading = 0;

    @Override
    public void runOpMode() {
        initHardware();

        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        imu.resetYaw();
        targetHeading = 0;
//You CANNOT go negative direction--> turn to go backwards
        startFlywheel(FLYWHEEL_VELOCITY);
        driveDistance(64, 25, 0);
        turnTo(-135);
        waitForFlywheel();
        runMotor(indexMotor, 1.0, 2.0);
        stopFlywheel();
        driveDistance(5, 15, -135);
        driveDistance(24, 25, 45);

        stopMotor(indexMotor);
        stopMotor(intakeMotor);
        stopFlywheel();
        stopDrive();
    }

    private void initHardware() {
        frontLeft = hardwareMap.get(DcMotor.class, DriveConstants.FRONT_LEFT_NAME);
        frontRight = hardwareMap.get(DcMotor.class, DriveConstants.FRONT_RIGHT_NAME);
        backLeft = hardwareMap.get(DcMotor.class, DriveConstants.BACK_LEFT_NAME);
        backRight = hardwareMap.get(DcMotor.class, DriveConstants.BACK_RIGHT_NAME);

        frontLeft.setDirection(DriveConstants.FRONT_LEFT_DIRECTION);
        frontRight.setDirection(DriveConstants.FRONT_RIGHT_DIRECTION);
        backLeft.setDirection(DriveConstants.BACK_LEFT_DIRECTION);
        backRight.setDirection(DriveConstants.BACK_RIGHT_DIRECTION);

        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        imu = hardwareMap.get(IMU.class, IMU_NAME);
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(LOGO_DIRECTION, USB_DIRECTION)));

        intakeMotor = hardwareMap.get(DcMotor.class, IntakeConstants.INTAKE_NAME);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        indexMotor = hardwareMap.get(DcMotor.class, IndexConstants.INDEXER_NAME);
        indexMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flywheelMotor = hardwareMap.get(DcMotorEx.class, FlywheelConstants.FLYWHEEL_NAME);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void driveDistance(double inches, double inchesPerSecond, double fieldDirectionDegrees) {
        if (inches <= 0 || inchesPerSecond <= 0) return;

        double cruiseTime = inches / inchesPerSecond;
        double ramp = Math.min(RAMP_SECONDS, cruiseTime);
        double totalTime = cruiseTime + ramp;

        double directionRad = Math.toRadians(fieldDirectionDegrees);
        double fieldForward = Math.cos(directionRad);
        double fieldLeft = Math.sin(directionRad);

        timer.reset();
        while (opModeIsActive() && timer.seconds() < totalTime) {
            double t = timer.seconds();
            double scale = Math.min(1.0, Math.min(t / ramp, (totalTime - t) / ramp));
            scale = Math.max(0.0, scale);

            double heading = getHeading();
            double headingRad = Math.toRadians(heading);

            double robotForward = fieldForward * Math.cos(headingRad) + fieldLeft * Math.sin(headingRad);
            double robotLeft = -fieldForward * Math.sin(headingRad) + fieldLeft * Math.cos(headingRad);

            double speed = inchesPerSecond * scale;
            double y = speed * robotForward / MAX_INCHES_PER_SECOND;
            double x = -speed * robotLeft / (MAX_INCHES_PER_SECOND * STRAFE_MULTIPLIER);

            double error = angleWrap(targetHeading - heading);
            double rx = -error * HEADING_KP;

            setMecanumPowers(y, x, rx);

            telemetry.addData("Move", "%.1f in @ %.1f in/s, dir %.0f", inches, inchesPerSecond, fieldDirectionDegrees);
            telemetry.addData("Time", "%.2f / %.2f s", t, totalTime);
            telemetry.addData("Heading", "%.1f (target %.1f)", heading, targetHeading);
            telemetry.update();
        }
        stopDrive();
    }

    public void turnTo(double targetDegrees) {
        targetHeading = targetDegrees;
        timer.reset();

        while (opModeIsActive() && timer.seconds() < TURN_TIMEOUT_SECONDS) {
            double error = angleWrap(targetDegrees - getHeading());
            if (Math.abs(error) < TURN_TOLERANCE_DEGREES) break;

            double power = Range.clip(error * TURN_KP, -1, 1);
            if (Math.abs(power) < TURN_MIN_POWER) power = Math.signum(power) * TURN_MIN_POWER;

            setMecanumPowers(0, 0, -power);

            telemetry.addData("Turn", "target %.1f, error %.1f", targetDegrees, error);
            telemetry.update();
        }
        stopDrive();
    }

    public void waitSeconds(double seconds) {
        timer.reset();
        while (opModeIsActive() && timer.seconds() < seconds) {
            idle();
        }
    }

    public void runMotor(DcMotor motor, double power, double seconds) {
        motor.setPower(power);
        waitSeconds(seconds);
        motor.setPower(0);
    }

    public void startMotor(DcMotor motor, double power) {
        motor.setPower(power);
    }

    public void stopMotor(DcMotor motor) {
        motor.setPower(0);
    }

    public void startFlywheel(double velocity) {
        flywheelMotor.setVelocity(velocity);
    }

    public void waitForFlywheel() {
        timer.reset();
        while (opModeIsActive() && timer.seconds() < FLYWHEEL_SPINUP_TIMEOUT
                && Math.abs(flywheelMotor.getVelocity() - FLYWHEEL_VELOCITY) > FLYWHEEL_TOLERANCE) {
            telemetry.addData("Flywheel", "%.0f / %.0f", flywheelMotor.getVelocity(), FLYWHEEL_VELOCITY);
            telemetry.update();
        }
    }

    public void stopFlywheel() {
        flywheelMotor.setVelocity(0);
    }

    private void setMecanumPowers(double y, double x, double rx) {
        double fl = y + x + rx;
        double bl = y - x + rx;
        double fr = y - x - rx;
        double br = y + x - rx;

        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(bl)), Math.max(Math.abs(fr), Math.abs(br))));

        frontLeft.setPower(fl / max);
        backLeft.setPower(bl / max);
        frontRight.setPower(fr / max);
        backRight.setPower(br / max);
    }

    private void stopDrive() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }

    private double getHeading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    private double angleWrap(double degrees) {
        while (degrees > 180) degrees -= 360;
        while (degrees < -180) degrees += 360;
        return degrees;
    }
}