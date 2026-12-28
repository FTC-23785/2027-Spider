package org.firstinspires.ftc.teamcode.subsystems.IntakeArm;

import static org.firstinspires.ftc.teamcode.subsystems.IntakeArm.IntakeArmConstants.*;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class IntakeArmSubsystem {
    private final Gamepad gamepad1;
    private final Servo servo;

    public IntakeArmSubsystem(HardwareMap hardwareMap, Gamepad gamepad1) {
        this.gamepad1 = gamepad1;
        servo = hardwareMap.get(Servo.class, SERVO_NAME);
        servo.setPosition(UP);
    }

    public void loop() {
        if (gamepad1.dpad_up) servo.setPosition(UP);
        if (gamepad1.dpad_down) servo.setPosition(DOWN);
    }
}