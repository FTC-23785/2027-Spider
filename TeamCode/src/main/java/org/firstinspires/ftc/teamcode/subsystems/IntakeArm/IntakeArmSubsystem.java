package org.firstinspires.ftc.teamcode.subsystems.IntakeArm;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class IntakeArmSubsystem {
    private HardwareMap hardwareMap;
    private Gamepad gamepad1;
    private static IntakeArmSubsystem instance;
    private Servo intakeServo;
    private boolean deployed = false;
    private boolean previousDpadUp = false;

    private IntakeArmSubsystem(HardwareMap hardwareMap, Gamepad gamepad1) {
        this.hardwareMap = hardwareMap;
        this.gamepad1 = gamepad1;
    }

    public static IntakeArmSubsystem getInstance(HardwareMap hardwareMap, Gamepad gamepad1) {
        if (instance == null) {
            instance = new IntakeArmSubsystem(hardwareMap, gamepad1);
        } else {
            instance.hardwareMap = hardwareMap;
            instance.gamepad1 = gamepad1;
        }
        return instance;
    }

    public void init() {
        intakeServo = hardwareMap.get(Servo.class, IntakeArmConstants.servoName);
        deployed = false;
        previousDpadUp = false;
        intakeServo.setPosition(IntakeArmConstants.up);
    }

    public void loop() {
        boolean dpadUp = gamepad1.dpad_up;
        if (dpadUp && !previousDpadUp) {
            deployed = !deployed;
        }
        previousDpadUp = dpadUp;

        intakeServo.setPosition(deployed ? IntakeArmConstants.deployed : IntakeArmConstants.up);
    }

    public boolean isDeployed() {
        return deployed;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Intake Arm", deployed ? "DEPLOYED" : "UP");
        telemetry.addData("Arm Servo Pos", intakeServo.getPosition());
    }
}