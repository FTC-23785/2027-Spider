package org.firstinspires.ftc.teamcode.subsystems.Vision;


import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import java.util.ArrayList;
import java.util.List;
import com.qualcomm.robotcore.hardware.HardwareMap;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import androidx.appcompat.widget.ActivityChooserView;

import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Robot;

import java.util.List;

public class VisionSubsystem {
    Limelight3A limelight;
    HardwareMap hardwareMap;
    LLResult result;

    List<Integer> goodtags;

    private static VisionSubsystem instance;
    public void init() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100); // This sets how often we ask Limelight for data (100 times per second)
        limelight.start(); // This tells Limelight to start looking!
        telemetry.addData("alliance", Robot.getAlliance());
        if(Robot.getAlliance() == Alliance.RED){
            goodtags = List.of(1, 2, 3, 4);
        } else if(Robot.getAlliance() == Alliance.BLUE){
            goodtags = List.of(1, 2, 3, 4);
        }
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
    private int findId () {
        for (int goodtag : goodtags) {
            result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
                for (LLResultTypes.FiducialResult tag : tags) {
                    int id = tag.getFiducialId();
                    if (id == goodtag) {
                        return tag.getFiducialId();
                    }
                }
            }
        }

    }
    public void loop(){
        if (result != null && result.isValid()) {
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        }


        }

//                telemetry.addData("AprilTag ID", id);
//                telemetry.addData("X Angle", tag.getTargetXDegrees());
//                telemetry.addData("Y Angle", tag.getTargetYDegrees());
//            telemetry.addData("Limelight", "No targets detected");
//
//        telemetry.update();


    }


