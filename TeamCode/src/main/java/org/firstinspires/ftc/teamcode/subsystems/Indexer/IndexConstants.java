package org.firstinspires.ftc.teamcode.subsystems.Indexer;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class IndexConstants {
    public static final String INDEXER_NAME = "index";
    public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;

    public enum IndexState {
        SHOOT(1.0),
        STOP(0.0);

        private final double power;

        IndexState(double power) {
            this.power = power;
        }

        public double getPower() {
            return power;
        }
    }
}