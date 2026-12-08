package org.firstinspires.ftc.teamcode.subsystems.Indexer;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class IndexConstants {
    public static final String INDEXER_NAME = "index";
    public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final double kP = 1;
    public static final double kI = 0;
    public static final double kD = 0;
    public static final double kF = 0;

    public enum IndexState {
        SHOOT(100),
        STOP(0.0);

        private final double velocity;
        IndexState(double velocity) {
            this.velocity = velocity;
        }

        public double getVelocity() {
            return velocity;
        }
    }
}