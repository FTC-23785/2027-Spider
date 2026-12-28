package org.firstinspires.ftc.teamcode.subsystems.Vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Robot;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

public class VisionSubsystem {
    private static VisionSubsystem instance;

    public static VisionSubsystem getInstance(HardwareMap hardwareMap, Telemetry telemetry) {
        if (instance == null) {
            instance = new VisionSubsystem(hardwareMap, telemetry);
        } else {
            instance.hardwareMap = hardwareMap;
            instance.telemetry = telemetry;
        }
        return instance;
    }

    private static class ClusterView {
        final int baseId;
        final List<LLResultTypes.FiducialResult> tags = new ArrayList<>();
        double centerTxDeg;

        ClusterView(int baseId) {
            this.baseId = baseId;
        }
    }

    private static class RowMemory {
        double slopeX;
        long timeMs;
    }

    private HardwareMap hardwareMap;
    private Telemetry telemetry;
    private Limelight3A limelight;

    private List<Integer> approvedClusters = Collections.emptyList();

    private final List<Integer> visibleIds = new ArrayList<>();

    private final Map<Integer, RowMemory> rowMemory = new HashMap<>();

    private ClusterView target = null;

    private VisionSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;
    }

    public void init() {
        limelight = hardwareMap.get(Limelight3A.class, VisionConstants.LIMELIGHT_NAME);
        limelight.pipelineSwitch(VisionConstants.APRILTAG_PIPELINE);
        limelight.setPollRateHz(VisionConstants.POLL_RATE_HZ);
        limelight.start();

        visibleIds.clear();
        rowMemory.clear();
        target = null;

        Alliance alliance = Robot.getAlliance();
        if (alliance == Alliance.RED) {
            approvedClusters = VisionConstants.RED_CLUSTERS;
        } else if (alliance == Alliance.BLUE) {
            approvedClusters = VisionConstants.BLUE_CLUSTERS;
        } else {
            approvedClusters = Collections.emptyList();
        }

        telemetry.addData("Vision alliance", alliance);
        telemetry.addData("Vision our clusters", approvedClusters);
    }

    public void loop() {
        visibleIds.clear();
        target = null;

        List<ClusterView> clusters = new ArrayList<>();

        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()
                && result.getStaleness() < VisionConstants.MAX_STALENESS_MS) {
            Map<Integer, ClusterView> byBase = new HashMap<>();
            for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                int id = tag.getFiducialId();
                int base = approvedClusterBaseOf(id);
                if (base < 0) {
                    continue;
                }
                visibleIds.add(id);

                ClusterView cv = byBase.get(base);
                if (cv == null) {
                    cv = new ClusterView(base);
                    byBase.put(base, cv);
                }
                cv.tags.add(tag);
            }

            for (ClusterView cv : byBase.values()) {
                solveCenter(cv);
                clusters.add(cv);
            }

            target = pickTarget(clusters);
        }

        telemetry.addData("Vision our visible IDs", visibleIds);
        if (target != null) {
            telemetry.addData("Vision target cluster", target.baseId);
            telemetry.addData("Vision tags used", target.tags.size());
            telemetry.addData("Vision tx (deg)", "%.2f", target.centerTxDeg);
            telemetry.addData("Vision aligned", isAligned());
        } else {
            telemetry.addData("Vision target", "none");
        }
    }

    public void stop() {
        if (limelight != null) {
            limelight.stop();
        }
    }


    private int approvedClusterBaseOf(int id) {
        for (int base : approvedClusters) {
            if (id >= base && id < base + VisionConstants.TAGS_PER_CLUSTER) {
                return base;
            }
        }
        return -1;
    }

    private void solveCenter(ClusterView cv) {
        int n = cv.tags.size();
        double[] offset = new double[n];
        double[] tanX = new double[n];

        for (int i = 0; i < n; i++) {
            LLResultTypes.FiducialResult tag = cv.tags.get(i);
            offset[i] = VisionConstants.TAG_OFFSETS_IN[tag.getFiducialId() - cv.baseId];
            tanX[i] = Math.tan(Math.toRadians(tag.getTargetXDegrees()));
        }

        double centerTanX;
        long now = System.currentTimeMillis();

        if (n >= 2) {
            double meanO = 0, meanX = 0;
            for (int i = 0; i < n; i++) {
                meanO += offset[i];
                meanX += tanX[i];
            }
            meanO /= n;
            meanX /= n;

            double varO = 0, covX = 0;
            for (int i = 0; i < n; i++) {
                double dO = offset[i] - meanO;
                varO += dO * dO;
                covX += dO * (tanX[i] - meanX);
            }

            if (varO > 1e-9) {
                double slopeX = covX / varO;
                centerTanX = meanX - slopeX * meanO;

                RowMemory mem = rowMemory.get(cv.baseId);
                if (mem == null) {
                    mem = new RowMemory();
                    rowMemory.put(cv.baseId, mem);
                }
                mem.slopeX = slopeX;
                mem.timeMs = now;
            } else {
                centerTanX = meanX;
            }
        } else {
            RowMemory mem = rowMemory.get(cv.baseId);
            if (mem != null && now - mem.timeMs <= VisionConstants.ROW_MEMORY_MS) {
                centerTanX = tanX[0] - mem.slopeX * offset[0];
            } else {
                centerTanX = tanX[0];
            }
        }

        cv.centerTxDeg = Math.toDegrees(Math.atan(centerTanX));
    }

    private ClusterView pickTarget(List<ClusterView> clusters) {
        ClusterView best = null;
        for (ClusterView cv : clusters) {
            if (best == null
                    || cv.tags.size() > best.tags.size()
                    || (cv.tags.size() == best.tags.size()
                    && Math.abs(cv.centerTxDeg) < Math.abs(best.centerTxDeg))) {
                best = cv;
            }
        }
        return best;
    }

    public boolean hasTarget() {
        return target != null;
    }

    public double getTx() {
        return target != null ? target.centerTxDeg : 0.0;
    }
//TODO use Ty for flywheel speed for hood

//    public double getTy() {
//        return target != null ? target.centerTyDeg : 0.0;
//    }

    public boolean isAligned() {
        return hasTarget() && Math.abs(getTx()) <= VisionConstants.ALIGN_TOLERANCE_DEG;
    }

    public double getAlignTurnPower(double yawRate) {
        if (!hasTarget() || isAligned()) {
            return 0.0;
        }
        double turn = VisionConstants.ALIGN_DIRECTION * VisionConstants.ALIGN_KP * getTx()
                - yawRate * VisionConstants.ALIGN_KD;

        if (Math.abs(turn) < VisionConstants.ALIGN_MIN_POWER) {
            turn = Math.copySign(VisionConstants.ALIGN_MIN_POWER, turn);
        }

        double max = VisionConstants.ALIGN_MAX_POWER;
        return Math.max(-max, Math.min(max, turn));
    }
}