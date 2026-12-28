package org.firstinspires.ftc.teamcode.subsystems.Drive;

import static org.firstinspires.ftc.teamcode.subsystems.Drive.DriveConstants.*;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

public class DriveSubsystem {
    private final Gamepad gamepad1;
    private final DcMotor frontLeft, frontRight, backLeft, backRight;
    private final GoBildaPinpointDriver pinpoint;
    private final ElapsedTime turnTimer = new ElapsedTime();

    public boolean connected = false;
    public double x = 0;
    public double y = 0;
    public double heading = 0;
    private double turnRate = 0;
    private double targetHeading = 0;

    public DriveSubsystem(HardwareMap hardwareMap, Gamepad gamepad1) {
        this.gamepad1 = gamepad1;

        frontLeft = hardwareMap.get(DcMotor.class, FRONT_LEFT_NAME);
        frontRight = hardwareMap.get(DcMotor.class, FRONT_RIGHT_NAME);
        backLeft = hardwareMap.get(DcMotor.class, BACK_LEFT_NAME);
        backRight = hardwareMap.get(DcMotor.class, BACK_RIGHT_NAME);

        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setDirection(MOTOR_DIRECTION);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);
        pinpoint.setOffsets(X_POD_OFFSET, Y_POD_OFFSET, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(X_POD_DIRECTION, Y_POD_DIRECTION);
        pinpoint.resetPosAndIMU();
    }

    public void update() {
        pinpoint.update();
        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
        connected = status != GoBildaPinpointDriver.DeviceStatus.NOT_READY
                && status != GoBildaPinpointDriver.DeviceStatus.CALIBRATING;

        if (connected) {
            x = pinpoint.getPosX(DistanceUnit.INCH);
            y = pinpoint.getPosY(DistanceUnit.INCH);
            heading = pinpoint.getHeading(AngleUnit.DEGREES);
            turnRate = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
        } else {
            turnRate = 0;
            turnTimer.reset();
        }
    }

    public void resetPosition() {
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
        x = 0;
        y = 0;
        heading = 0;
        targetHeading = 0;
    }

    public void teleOp(boolean aiming, double tx) {
        if (gamepad1.yWasPressed()) resetPosition();
        if (gamepad1.bWasPressed()) targetHeading = heading + 180;

        double speed = gamepad1.left_trigger > BOOST_TRIGGER_THRESHOLD ? BOOST_SPEED : NORMAL_SPEED;
        double forward = -deadband(gamepad1.left_stick_y) * speed;
        double left = -deadband(gamepad1.left_stick_x) * speed;
        double turn = -deadband(gamepad1.right_stick_x) * speed;

        if (turn != 0) turnTimer.reset();

        if (aiming) {
            turn = turnPower(-tx);
            targetHeading = heading;
        } else if (turnTimer.seconds() < HEADING_HOLD_DELAY) {
            targetHeading = heading;
        } else {
            turn = turnPower(targetHeading - heading);
        }

        drive(forward, left, turn);
    }

    public void aim(double tx) {
        drive(0, 0, turnPower(-tx));
    }

    public boolean driveTo(double targetX, double targetY, double targetHeading) {
        if (!connected) {
            stop();
            return false;
        }

        double xError = targetX - x;
        double yError = targetY - y;
        double distance = Math.hypot(xError, yError);
        double headingError = AngleUnit.normalizeDegrees(targetHeading - heading);

        double scale = distance < POSITION_TOLERANCE ? 0 : Range.clip(distance * DRIVE_KP, MIN_POWER, AUTO_SPEED) / distance;
        drive(xError * scale, yError * scale, turnPower(headingError));

        return distance < POSITION_TOLERANCE && Math.abs(headingError) < HEADING_TOLERANCE;
    }

    private double turnPower(double error) {
        error = AngleUnit.normalizeDegrees(error);
        if (Math.abs(error) < TURN_TOLERANCE) return 0;

        double power = error * TURN_KP - turnRate * TURN_KD;
        return Math.signum(power) * Range.clip(Math.abs(power), MIN_POWER, MAX_TURN_POWER);
    }

    private void drive(double forward, double left, double turn) {
        if (connected) {
            double angle = Math.toRadians(heading);
            double rotatedForward = forward * Math.cos(angle) + left * Math.sin(angle);
            left = left * Math.cos(angle) - forward * Math.sin(angle);
            forward = rotatedForward;
        }

        double max = Math.max(1, Math.abs(forward) + Math.abs(left) + Math.abs(turn));

        frontLeft.setPower((forward - left - turn) / max);
        frontRight.setPower((forward + left + turn) / max);
        backLeft.setPower((forward + left - turn) / max);
        backRight.setPower((forward - left + turn) / max);
    }

    public void stop() {
        drive(0, 0, 0);
    }

    private double deadband(double value) {
        return Math.abs(value) < DEADBAND ? 0 : value;
    }
}