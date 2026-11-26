package org.firstinspires.ftc.teamcode.subsystems.Vision;


import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import java.util.List;
import com.qualcomm.robotcore.hardware.HardwareMap;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import java.util.List;

public class VisionSubsystem {
    Limelight3A limelight;
    HardwareMap hardwareMap;
    LLResult result;

    private static VisionSubsystem instance;
    public void init() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100); // This sets how often we ask Limelight for data (100 times per second)
        limelight.start(); // This tells Limelight to start looking!
    }

    public VisionSubsystem(HardwareMap hardwareMap){
        this.hardwareMap = hardwareMap;
    }

    public VisionSubsystem getInstance(HardwareMap hardwareMap){
        if(instance == null) {
            instance = new VisionSubsystem(hardwareMap);
        }
        return instance;
    }
    private boolean confId (int chosenId) {
        result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
            for (LLResultTypes.FiducialResult tag : tags) {
                int id = tag.getFiducialId();
                if(id == chosenId){
                    return true;
                }
            }
        }
        return false;
    }
    public void loop(){



//                telemetry.addData("AprilTag ID", id);
//                telemetry.addData("X Angle", tag.getTargetXDegrees());
//                telemetry.addData("Y Angle", tag.getTargetYDegrees());
//            telemetry.addData("Limelight", "No targets detected");
//
//        telemetry.update();


    }


}
