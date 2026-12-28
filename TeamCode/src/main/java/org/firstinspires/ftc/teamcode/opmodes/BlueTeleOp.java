package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Drive.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Indexer.IndexSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeArm.IntakeArmSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Shooter.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Vision.VisionSubsystem;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Robot;

@TeleOp(name = "Blue Main", group = "Main")
public class BlueTeleOp extends OpMode {
    DriveSubsystem drive;
    IndexSubsystem index;
    IntakeSubsystem intake;
    FlywheelSubsystem flywheel;
    IntakeArmSubsystem intakeArm;
    VisionSubsystem vision;

    @Override
    public void init() {
        Robot.setAlliance(Alliance.BLUE);

        index = IndexSubsystem.getInstance(hardwareMap, gamepad1);
        drive = DriveSubsystem.getInstance(hardwareMap, gamepad1);
        intake = IntakeSubsystem.getInstance(hardwareMap, gamepad1);
        flywheel = FlywheelSubsystem.getInstance(hardwareMap);
        intakeArm = IntakeArmSubsystem.getInstance(hardwareMap, gamepad1);
        vision = VisionSubsystem.getInstance(hardwareMap, telemetry);

        drive.init();
        intake.init();
        index.init();
        flywheel.init();
        intakeArm.init();
        vision.init();
    }

    @Override
    public void init_loop() {
        vision.loop();
    }

    @Override
    public void loop() {
        vision.loop();

        if (gamepad1.a && vision.hasTarget()) {
            drive.driveWithTurn(vision.getAlignTurnPower(drive.getYawRate()));
        } else {
            drive.drive();
        }

        intake.loop();
        index.loop();
        intakeArm.loop();
        flywheel.idle();

        telemetry.addData("Align ready (hold A)", vision.hasTarget());
        telemetry.addData("flywheel target", flywheel.targetVelocityTPS);
        telemetry.addData("flywheel velocity", flywheel.getVelocity());
    }

    @Override
    public void stop() {
        vision.stop();
    }
}