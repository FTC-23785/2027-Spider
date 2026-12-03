package org.firstinspires.ftc.teamcode.subsystems.IntakeArm;


import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.Drive.DriveConstants;

public class IntakeArmSubsystem {
    final private HardwareMap hardwareMap;
    final private Gamepad gamepad1;
    private static IntakeArmSubsystem instance;
    private Servo intakeServo;


    public IntakeArmSubsystem(HardwareMap hardwareMap, Gamepad gamepad1){
        this.hardwareMap = hardwareMap;
        this.gamepad1 = gamepad1;
    }

    public static IntakeArmSubsystem getInstance(HardwareMap hardwareMap, Gamepad gamepad1){
        if(instance == null){
            instance = new IntakeArmSubsystem(hardwareMap, gamepad1);
        }
        return instance;
    }
    public void init(){
        intakeServo = hardwareMap.get(Servo.class,IntakeArmConstants.servoName);

    }
    public void loop(){
        if(gamepad1.b) {
            intakeServo.setPosition(IntakeArmConstants.deployed);
        }else {
            intakeServo.setPosition(IntakeArmConstants.up);
       }
        telemetry.addData("servo pos", intakeServo.getPosition());
        telemetry.update();
    }

}
