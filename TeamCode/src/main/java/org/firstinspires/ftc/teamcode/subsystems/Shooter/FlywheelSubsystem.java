package org.firstinspires.ftc.teamcode.subsystems.Shooter;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class FlywheelSubsystem {

    private static FlywheelSubsystem instance;

    private DcMotorEx flywheelMotor;
    private HardwareMap hardwareMap;
    private Gamepad gamepad1;

    private double targetVelocityTPS = 0.0;

    private FlywheelSubsystem(HardwareMap hardwareMap, Gamepad gamepad1) {
        this.hardwareMap = hardwareMap;
        this.gamepad1 = gamepad1;
    }

    public static FlywheelSubsystem getInstance(HardwareMap hardwareMap, Gamepad gamepad1) {
        if (instance == null) {
            instance = new FlywheelSubsystem(hardwareMap, gamepad1);
        } else {
            instance.hardwareMap = hardwareMap;
            instance.gamepad1 = gamepad1;
        }
        return instance;
    }

    public void init() {
        flywheelMotor = hardwareMap.get(DcMotorEx.class, FlywheelConstants.MOTOR_NAME);

        flywheelMotor.setPower(0.0);
        flywheelMotor.setDirection(FlywheelConstants.MOTOR_DIRECTION);
        flywheelMotor.setZeroPowerBehavior(FlywheelConstants.ZERO_POWER_BEHAVIOR);
        flywheelMotor.setMode(FlywheelConstants.RUN_MODE);
        flywheelMotor.setVelocityPIDFCoefficients(
                FlywheelConstants.kP,
                FlywheelConstants.kI,
                FlywheelConstants.kD,
                FlywheelConstants.kF
        );

        targetVelocityTPS = 0.0;
    }

    public void setVelocity(double ticksPerSecond) {
        if (!Double.isFinite(ticksPerSecond)) {
            throw new IllegalArgumentException("Flywheel velocity must be finite.");
        }

        if (ticksPerSecond == 0.0) {
            stop();
            return;
        }

        targetVelocityTPS = ticksPerSecond;
        flywheelMotor.setVelocity(targetVelocityTPS);
    }

    public void stop() {
        targetVelocityTPS = 0.0;
        flywheelMotor.setPower(0.0);
    }

    public double getVelocity() {
        return flywheelMotor.getVelocity();
    }

    public double getTargetVelocity() {
        return targetVelocityTPS;
    }

    public boolean isAtSpeed() {
        return Math.abs(targetVelocityTPS) > 0.0
                && Math.abs(getVelocity() - targetVelocityTPS)
                <= FlywheelConstants.VELOCITY_TOLERANCE_TPS;
    }

    public void idle() {
        setVelocity(FlywheelConstants.SHOOT_VELOCITY_TPS);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("flywheel target", targetVelocityTPS);
        telemetry.addData("flywheel velocity", getVelocity());
        telemetry.addData("motor power", flywheelMotor.getPower());
    }
}