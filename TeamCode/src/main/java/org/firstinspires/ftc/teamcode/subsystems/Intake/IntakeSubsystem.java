package org.firstinspires.ftc.teamcode.subsystems.Intake;

import static org.firstinspires.ftc.teamcode.subsystems.Intake.IntakeConstants.*;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class IntakeSubsystem {
    private final Gamepad gamepad1;
    private final DcMotorEx motor;
    private double speed = 0;

    public IntakeSubsystem(HardwareMap hardwareMap, Gamepad gamepad1) {
        this.gamepad1 = gamepad1;
        motor = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        motor.setVelocityPIDFCoefficients(kP, kI, kD, kF);
    }

    public void loop() {
        if (gamepad1.rightBumperWasPressed()) speed = speed == SPEED ? 0 : SPEED;
        if (gamepad1.leftBumperWasPressed()) speed = speed == -SPEED ? 0 : -SPEED;

        motor.setVelocity(gamepad1.right_trigger_pressed ? speed * SLOW_MULTIPLIER : speed);
    }

    public void run(boolean on) {
        motor.setVelocity(on ? SPEED : 0);
    }
}