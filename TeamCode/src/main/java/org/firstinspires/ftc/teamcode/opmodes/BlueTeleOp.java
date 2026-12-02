package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Drive.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Indexer.IndexSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeArm.IntakeArmSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Shooter.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Robot;

@TeleOp(name = "Main")
public class BlueTeleOp extends OpMode {



    DriveSubsystem drive;
    IndexSubsystem index;
    IntakeSubsystem intake;
    FlywheelSubsystem flywheel;
    IntakeArmSubsystem intakeArm;





    @Override
    public void init() {
        Robot.setAlliance(Alliance.BLUE);
        index = IndexSubsystem.getInstance(hardwareMap, gamepad1);
        drive = DriveSubsystem.getInstance(hardwareMap, gamepad1);
        intake = IntakeSubsystem.getInstance(hardwareMap, gamepad1);
        flywheel = FlywheelSubsystem.getInstance(hardwareMap, gamepad1);
        intakeArm = IntakeArmSubsystem.getInstance(hardwareMap, gamepad1);

        drive.init();
        intake.init();
        index.init();
        flywheel.init();
        intakeArm.init();

    }

    @Override
    public void loop() {
        // Each subsystem reads the gamepad itself
        drive.drive();
        intake.loop();   // bumpers: right = forward toggle, left = reverse toggle
        index.loop();
        flywheel.idle();
        intake.loop();

    }
}