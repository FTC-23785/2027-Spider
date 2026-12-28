package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.subsystems.Shooter.FlywheelConstants.TUNER_START_SPEED;
import static org.firstinspires.ftc.teamcode.subsystems.Shooter.FlywheelConstants.TUNER_STEP;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Drive.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Indexer.IndexSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeArm.IntakeArmSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Shooter.FlywheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Vision.VisionSubsystem;
import org.firstinspires.ftc.teamcode.util.Alliance;

@TeleOp(name = "Flywheel Tuner", group = "Test")
public class FlywheelTuner extends OpMode {
    private DriveSubsystem drive;
    private VisionSubsystem vision;
    private FlywheelSubsystem flywheel;
    private IndexSubsystem index;
    private IntakeSubsystem intake;
    private IntakeArmSubsystem intakeArm;

    private double speed = TUNER_START_SPEED;

    @Override
    public void init() {
        drive = new DriveSubsystem(hardwareMap, gamepad1);
        vision = new VisionSubsystem(hardwareMap, Alliance.BLUE);
        flywheel = new FlywheelSubsystem(hardwareMap);
        index = new IndexSubsystem(hardwareMap, gamepad1);
        intake = new IntakeSubsystem(hardwareMap, gamepad1);
        intakeArm = new IntakeArmSubsystem(hardwareMap, gamepad1);
    }

    @Override
    public void init_loop() {
        drive.update();
        vision.loop();
        telemetry.addData("Pinpoint connected", drive.connected);
        telemetry.addData("Sees hive", vision.hasTarget);
    }

    @Override
    public void loop() {
        drive.update();
        vision.loop();

        drive.teleOp(gamepad1.a && vision.hasTarget, vision.tx);

        if (gamepad1.dpadRightWasPressed()) speed += TUNER_STEP;
        if (gamepad1.dpadLeftWasPressed()) speed -= TUNER_STEP;
        flywheel.setSpeed(speed);

        index.loop(flywheel.isReady());
        intake.loop();
        intakeArm.loop();

        telemetry.addData("Pinpoint connected", drive.connected);
        telemetry.addData("Position", "x %.1f, y %.1f, heading %.1f", drive.x, drive.y, drive.heading);
        telemetry.addData("Sees hive (hold A to aim)", vision.hasTarget);
        telemetry.addData("Distance", "%.1f", vision.distance);
        telemetry.addData("Flywheel", "%.0f / %.0f", flywheel.getSpeed(), flywheel.target);
    }

    @Override
    public void stop() {
        vision.stop();
    }
}