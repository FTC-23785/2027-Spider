package org.firstinspires.ftc.teamcode.subsystems.Intake;

public class IntakeConstants {
    public static final String INTAKE_NAME = "intake";
    public static final double SLOW_MULTIPLIER = 0.45;
    public static final double kP = 10;
    public static final double kI = 2;
    public static final double kD = 0;
    public static final double kF = 10;
    public enum intakeState {
        FORWARD(600),
        REVERSE(-600),
        STOP(0.0);

        private final double velocity;
        intakeState(double velocity) {
            this.velocity = velocity;
        }

        public double getVelocity() {
            return velocity;
        }
    }
}