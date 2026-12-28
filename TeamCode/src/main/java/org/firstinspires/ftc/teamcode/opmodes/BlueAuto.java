package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.Drive.DriveConstants;
import org.firstinspires.ftc.teamcode.subsystems.Drive.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Indexer.IndexConstants;
import org.firstinspires.ftc.teamcode.subsystems.Indexer.IndexSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Intake.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.Intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Shooter.FlywheelConstants;
import org.firstinspires.ftc.teamcode.subsystems.Shooter.FlywheelSubsystem;

@Autonomous(name = "BlueAuto", group = "Auto")
public class BlueAuto extends LinearOpMode{


        public static double MAX_INCHES_PER_SECOND = 50.0;
        public static double STRAFE_MULTIPLIER = 0.8;
        public static double RAMP_SECONDS = 0.25;

        public static double FLYWHEEL_VELOCITY = FlywheelConstants.SHOOT_VELOCITY_TPS;
        public static double FLYWHEEL_TOLERANCE = 30;

        private DriveSubsystem drive;
        private FlywheelSubsystem flywheel;
        private IntakeSubsystem intake;
        private IndexSubsystem index;

        private final ElapsedTime timer = new ElapsedTime();
        private double targetHeading = 0;

        @Override
        public void runOpMode() {
            drive = DriveSubsystem.getInstance(hardwareMap, gamepad1);
            flywheel = FlywheelSubsystem.getInstance(hardwareMap);
            intake = IntakeSubsystem.getInstance(hardwareMap, gamepad1);
            index = IndexSubsystem.getInstance(hardwareMap, gamepad1);

            drive.init();
            flywheel.init();
            intake.init();
            index.init();

            telemetry.addLine("Ready");
            telemetry.update();

            waitForStart();
            if (isStopRequested()) return;

            drive.resetHeading();
            targetHeading = 0;
//You CANNOT go negative direction--> turn to go backwards
            startFlywheel();
            startIntake();
            driveDistance(5, 15, 0);
            turnTo(-180);
            waitForFlywheel(10.0);
            stopFlywheel();
            turnTo(90);
            driveDistance(48, 15, 90);
            turnTo(0);
            driveDistance(90, 15, 0);

            stopAll();
        }

        public void driveDistance(double inches, double inchesPerSecond, double fieldDirectionDegrees) {
            if (inches <= 0 || inchesPerSecond <= 0) return;

            double cruiseTime = inches / inchesPerSecond;
            double ramp = Math.min(RAMP_SECONDS, cruiseTime);
            double totalTime = cruiseTime + ramp;

            double directionRad = Math.toRadians(fieldDirectionDegrees);
            double fieldForward = Math.cos(directionRad);
            double fieldLeft = Math.sin(directionRad);

            timer.reset();
            while (opModeIsActive() && timer.seconds() < totalTime) {
                double t = timer.seconds();
                double scale = Math.min(1.0, Math.min(t / ramp, (totalTime - t) / ramp));
                scale = Math.max(0.0, scale);

                double heading = drive.getYaw();
                double headingRad = Math.toRadians(heading);

                double robotForward = fieldForward * Math.cos(headingRad) + fieldLeft * Math.sin(headingRad);
                double robotLeft = -fieldForward * Math.sin(headingRad) + fieldLeft * Math.cos(headingRad);

                double speed = inchesPerSecond * scale;
                double forward = -speed * robotForward / MAX_INCHES_PER_SECOND;
                double strafe = speed * robotLeft / (MAX_INCHES_PER_SECOND * STRAFE_MULTIPLIER);
                double turn = headingCorrection(heading);

                drive.drive(forward, strafe, turn);

                telemetry.addData("Move", "%.1f in @ %.1f in/s, dir %.0f", inches, inchesPerSecond, fieldDirectionDegrees);
                telemetry.addData("Time", "%.2f / %.2f s", t, totalTime);
                telemetry.addData("Heading", "%.1f (target %.1f)", heading, targetHeading);
                addFlywheelTelemetry();
                telemetry.update();
            }
            drive.stop();
        }

        public void turnTo(double targetDegrees) {
            targetHeading = targetDegrees;
            timer.reset();

            while (opModeIsActive() && timer.seconds() < DriveConstants.TURN_TIMEOUT_SECONDS) {
                double error = AngleUnit.normalizeDegrees(targetDegrees - drive.getYaw());
                if (Math.abs(error) <= DriveConstants.TURN_TOLERANCE_DEGREES) break;

                double magnitude = Math.abs(error * DriveConstants.TURN_KP);
                magnitude = Math.max(DriveConstants.TURN_MIN_POWER, Math.min(DriveConstants.TURN_MAX_POWER, magnitude));

                drive.drive(0, 0, Math.signum(error) * magnitude * DriveConstants.TURN_DIRECTION);

                telemetry.addData("Turn", "target %.1f, error %.1f", targetDegrees, error);
                addFlywheelTelemetry();
                telemetry.update();
            }
            drive.stop();
        }

        private double headingCorrection(double heading) {
            double error = AngleUnit.normalizeDegrees(targetHeading - heading);
            double correction = error * DriveConstants.HEADING_HOLD_KP * DriveConstants.TURN_DIRECTION;
            return Math.max(-DriveSubsystem.HEADING_HOLD_MAX_POWER, Math.min(DriveSubsystem.HEADING_HOLD_MAX_POWER, correction));
        }

        public void wait(double seconds) {
            timer.reset();
            while (opModeIsActive() && timer.seconds() < seconds) {
                idle();
            }
        }

        public void startFlywheel() {
            flywheel.setVelocity(FLYWHEEL_VELOCITY);
        }

        public void stopFlywheel() {
            flywheel.stop();
        }

        public boolean flywheelAtSpeed() {
            double target = flywheel.getTargetVelocity();
            return Math.abs(target) > 0 && Math.abs(flywheel.getVelocity() - target) <= FLYWHEEL_TOLERANCE;
        }

        public void waitForFlywheel(double feedSeconds) {
            ElapsedTime loopTimer = new ElapsedTime();
            double fedTime = 0;

            while (opModeIsActive() && fedTime < feedSeconds) {
                double dt = loopTimer.seconds();
                loopTimer.reset();

                boolean atSpeed = flywheelAtSpeed();
                if (atSpeed) {
                    index.setState(IndexConstants.IndexState.SHOOT);
                    fedTime += dt;
                } else {
                    index.setState(IndexConstants.IndexState.STOP);
                }

                addFlywheelTelemetry();
                telemetry.addData("Indexer", atSpeed ? "FEEDING" : "WAITING");
                telemetry.addData("Fed", "%.2f / %.2f s", fedTime, feedSeconds);
                telemetry.update();
            }
            stopIndexer();
        }

        public void stopIndexer() {
            index.setState(IndexConstants.IndexState.STOP);
        }

        public void startIntake() {
            intake.setState(IntakeConstants.intakeState.FORWARD);
        }

        public void reverseIntake() {
            intake.setState(IntakeConstants.intakeState.REVERSE);
        }

        public void stopIntake() {
            intake.setState(IntakeConstants.intakeState.STOP);
        }

        private void stopAll() {
            stopIndexer();
            stopIntake();
            stopFlywheel();
            drive.stop();
        }

        private void addFlywheelTelemetry() {
            telemetry.addData("Flywheel", "%.0f / %.0f", flywheel.getVelocity(), flywheel.getTargetVelocity());
        }
}

