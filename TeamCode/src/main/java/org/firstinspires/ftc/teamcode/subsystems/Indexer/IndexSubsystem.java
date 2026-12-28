package org.firstinspires.ftc.teamcode.subsystems.Indexer;

import static org.firstinspires.ftc.teamcode.subsystems.Indexer.IndexConstants.*;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class IndexSubsystem {
    private final Gamepad gamepad1;
    private final CRServo servo;

    public IndexSubsystem(HardwareMap hardwareMap, Gamepad gamepad1) {
        this.gamepad1 = gamepad1;
        servo = hardwareMap.get(CRServo.class, INDEXER_NAME);
    }

    public void loop(boolean flywheelReady) {
        if (gamepad1.x) {
            servo.setPower(REVERSE_POWER);
        } else {
            feed(gamepad1.right_trigger_pressed && (flywheelReady || gamepad1.dpad_left));
        }
    }

    public void feed(boolean on) {
        servo.setPower(on ? FEED_POWER : 0);
    }
}