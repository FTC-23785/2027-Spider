package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.subsystems.Drive.DriveConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

@Autonomous(name = "ForwardAuto")
public class ForwardAuto extends LinearOpMode {
    private static final double POWER = 0.4;
    private static final double DRIVE_TIME_SECONDS = 1.0;

    @Override
    public void runOpMode() {
        DcMotor[] motors = {
                hardwareMap.get(DcMotor.class, FRONT_LEFT_NAME),
                hardwareMap.get(DcMotor.class, FRONT_RIGHT_NAME),
                hardwareMap.get(DcMotor.class, BACK_LEFT_NAME),
                hardwareMap.get(DcMotor.class, BACK_RIGHT_NAME)
        };

        for (DcMotor motor : motors) motor.setDirection(MOTOR_DIRECTION);

        waitForStart();

        for (DcMotor motor : motors) motor.setPower(POWER);
        sleep((long) (DRIVE_TIME_SECONDS * 1000));
        for (DcMotor motor : motors) motor.setPower(0);
    }
}