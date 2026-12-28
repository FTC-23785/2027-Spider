package org.firstinspires.ftc.teamcode.subsystems.Shooter;

import static org.firstinspires.ftc.teamcode.subsystems.Shooter.FlywheelConstants.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class FlywheelSubsystem {
    private final DcMotorEx motor;
    public double target = 0;

    public FlywheelSubsystem(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);
        motor.setDirection(MOTOR_DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocityPIDFCoefficients(kP, kI, kD, kF);
    }

    public void setSpeed(double speed) {
        target = speed;
        motor.setVelocity(speed);
    }

    public void setSpeedForDistance(double distance) {
        double speed = 0;
        for (double coefficient : SPEED_EQUATION) speed = speed * distance + coefficient;
        setSpeed(speed);
    }

    public double getSpeed() {
        return motor.getVelocity();
    }

    public boolean isReady() {
        return target > 0 && Math.abs(getSpeed() - target) <= TOLERANCE;
    }
}