package org.firstinspires.ftc.teamcode.subsystems.Indexer;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.Indexer.IndexConstants.IndexState;

public class IndexSubsystem {
    private Gamepad gamepad1;
    private HardwareMap hardwareMap;

    private DcMotor indexerMotor;

    private static IndexSubsystem instance;

    private IndexSubsystem(HardwareMap hardwareMap, Gamepad gamepad1) {
        this.hardwareMap = hardwareMap;
        this.gamepad1 = gamepad1;
    }

    public static IndexSubsystem getInstance(HardwareMap hardwareMap, Gamepad gamepad1) {
        if (instance == null) {
            instance = new IndexSubsystem(hardwareMap, gamepad1);
        } else {
            // refresh references in case a new OpMode started
            instance.hardwareMap = hardwareMap;
            instance.gamepad1 = gamepad1;
        }
        return instance;
    }

    public void setState(IndexState state) {
        indexerMotor.setPower(state.getPower());
    }


    public void init() {
        indexerMotor = hardwareMap.get(DcMotor.class, IndexConstants.INDEXER_NAME);
        indexerMotor.setDirection(IndexConstants.DIRECTION);
        indexerMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        indexerMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        setState(IndexState.STOP);
    }

    public void loop() {

        if (gamepad1.right_trigger_pressed) {
            setState(IndexState.SHOOT);
        } else {
            setState(IndexState.STOP);
        }
    }
}