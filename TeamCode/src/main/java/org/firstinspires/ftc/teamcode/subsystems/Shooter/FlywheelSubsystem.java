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
        int last = DISTANCES.length - 1;
        double speed = distance <= DISTANCES[0] ? SPEEDS[0] : SPEEDS[last];

        for (int i = 0; i < last; i++) {
            if (distance > DISTANCES[i] && distance <= DISTANCES[i + 1]) {
                double percent = (distance - DISTANCES[i]) / (DISTANCES[i + 1] - DISTANCES[i]);
                speed = SPEEDS[i] + percent * (SPEEDS[i + 1] - SPEEDS[i]);
            }
        }

        setSpeed(speed);
    }

    public double getSpeed() {
        return motor.getVelocity();
    }

    public boolean isReady() {
        return target > 0 && Math.abs(getSpeed() - target) <= TOLERANCE;
    }

    public void stop() {
        target = 0;
        motor.setPower(0);
    }
}