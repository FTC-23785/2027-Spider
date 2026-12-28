package org.firstinspires.ftc.teamcode.subsystems.Vision;

import static org.firstinspires.ftc.teamcode.subsystems.Vision.VisionConstants.*;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.util.Alliance;

public class VisionSubsystem {
    private final Limelight3A limelight;
    private final int[] clusters;
    private double slope = 0;

    public boolean hasTarget = false;
    public double tx = 0;
    public double distance = DEFAULT_DISTANCE;

    public VisionSubsystem(HardwareMap hardwareMap, Alliance alliance) {
        clusters = alliance == Alliance.RED ? RED_CLUSTERS : BLUE_CLUSTERS;
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();
    }

    public void loop() {
        hasTarget = false;

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > MAX_STALENESS_MS) return;

        int mostTags = 0;
        for (int cluster : clusters) {
            mostTags = Math.max(mostTags, checkCluster(result, cluster, mostTags));
        }
    }

    private int checkCluster(LLResult result, int cluster, int mostTags) {
        int count = 0;
        int first = 4;
        int last = -1;
        double[] tagX = new double[4];

        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int i = tag.getFiducialId() - cluster;
            if (i < 0 || i > 3) continue;

            tagX[i] = Math.tan(Math.toRadians(tag.getTargetXDegrees()));
            first = Math.min(first, i);
            last = Math.max(last, i);
            count++;
        }

        if (count == 0 || count < mostTags) return count;

        double newSlope = slope;
        if (last > first) newSlope = (tagX[last] - tagX[first]) / (TAG_OFFSETS[last] - TAG_OFFSETS[first]);
        double newTx = Math.toDegrees(Math.atan(tagX[first] - newSlope * TAG_OFFSETS[first]));
        if (count == mostTags && Math.abs(newTx) >= Math.abs(tx)) return count;

        slope = newSlope;
        tx = newTx;
        if (last > first) distance = 1 / Math.max(Math.abs(slope), 0.001);
        hasTarget = true;
        return count;
    }

    public void stop() {
        limelight.stop();
    }
}