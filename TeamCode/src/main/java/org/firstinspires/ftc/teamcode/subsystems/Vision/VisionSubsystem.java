package org.firstinspires.ftc.teamcode.subsystems.Vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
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
        double centerTyDeg;
        double heightIn = Double.NaN;

        ClusterView(int baseId) {
            this.baseId = baseId;
        }
    }

    private static class RowMemory {
        double slopeX;
        double slopeY;
        long timeMs;
    }

    private HardwareMap hardwareMap;
    private Telemetry telemetry;
    private Limelight3A limelight;

    private List<Integer> approvedClusters = Collections.emptyList();

    private final List<Integer> visibleIds = new ArrayList<>();

    private final Map<Integer, RowMemory> rowMemory = new HashMap<>();

    private ClusterView target = null;

    private boolean upCellConfirmed = false;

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
        upCellConfirmed = false;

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
        upCellConfirmed = false;

        List<ClusterView> clusters = new ArrayList<>();

        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()
                && result.getStaleness() < VisionConstants.MAX_STALENESS_MS) {
            Map<Integer, ClusterView> byBase = new HashMap<>();
            for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                int id = tag.getFiducialId();
                visibleIds.add(id);

                int base = clusterBaseOf(id);
                if (base < 0 || !approvedClusters.contains(base)) {
                    continue;
                }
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

            target = pickUpCell(clusters);
        }

        telemetry.addData("Vision visible IDs", visibleIds);
        StringBuilder heights = new StringBuilder();
        for (ClusterView cv : clusters) {
            heights.append(cv.baseId).append("=")
                    .append(Double.isNaN(cv.heightIn) ? "?" : String.format("%.1f", cv.heightIn))
                    .append("in  ");
        }
        telemetry.addData("Vision cluster heights", heights.length() > 0 ? heights.toString() : "none");
        if (target != null) {
            telemetry.addData("Vision target cluster", target.baseId);
            telemetry.addData("Vision tags used", target.tags.size());
            telemetry.addData("Vision up cell confirmed", upCellConfirmed);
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



    private static int clusterBaseOf(int id) {
        if (id < VisionConstants.FIRST_HIVE_TAG || id > VisionConstants.LAST_HIVE_TAG) {
            return -1;
        }
        int index = (id - VisionConstants.FIRST_HIVE_TAG) / VisionConstants.TAGS_PER_CLUSTER;
        return VisionConstants.FIRST_HIVE_TAG + index * VisionConstants.TAGS_PER_CLUSTER;
    }

    private void solveCenter(ClusterView cv) {
        int n = cv.tags.size();
        double[] offset = new double[n];
        double[] tanX = new double[n];
        double[] tanY = new double[n];
        double heightSum = 0;
        int heightCount = 0;

        for (int i = 0; i < n; i++) {
            LLResultTypes.FiducialResult tag = cv.tags.get(i);
            offset[i] = VisionConstants.TAG_OFFSETS_IN[tag.getFiducialId() - cv.baseId];
            tanX[i] = Math.tan(Math.toRadians(tag.getTargetXDegrees()));
            tanY[i] = Math.tan(Math.toRadians(tag.getTargetYDegrees()));

            double h = tagHeightInches(tag);
            if (!Double.isNaN(h)) {
                heightSum += h;
                heightCount++;
            }
        }
        cv.heightIn = heightCount > 0 ? heightSum / heightCount : Double.NaN;

        double centerTanX;
        double centerTanY;
        long now = System.currentTimeMillis();

        if (n >= 2) {
            double meanO = 0, meanX = 0, meanY = 0;
            for (int i = 0; i < n; i++) {
                meanO += offset[i];
                meanX += tanX[i];
                meanY += tanY[i];
            }
            meanO /= n;
            meanX /= n;
            meanY /= n;

            double varO = 0, covX = 0, covY = 0;
            for (int i = 0; i < n; i++) {
                double dO = offset[i] - meanO;
                varO += dO * dO;
                covX += dO * (tanX[i] - meanX);
                covY += dO * (tanY[i] - meanY);
            }

            if (varO > 1e-9) {
                double slopeX = covX / varO;
                double slopeY = covY / varO;
                centerTanX = meanX - slopeX * meanO;
                centerTanY = meanY - slopeY * meanO;

                RowMemory mem = rowMemory.get(cv.baseId);
                if (mem == null) {
                    mem = new RowMemory();
                    rowMemory.put(cv.baseId, mem);
                }
                mem.slopeX = slopeX;
                mem.slopeY = slopeY;
                mem.timeMs = now;
            } else {
                centerTanX = meanX;
                centerTanY = meanY;
            }
        } else {
            RowMemory mem = rowMemory.get(cv.baseId);
            if (mem != null && now - mem.timeMs <= VisionConstants.ROW_MEMORY_MS) {
                centerTanX = tanX[0] - mem.slopeX * offset[0];
                centerTanY = tanY[0] - mem.slopeY * offset[0];
            } else {
                centerTanX = tanX[0];
                centerTanY = tanY[0];
            }
        }

        cv.centerTxDeg = Math.toDegrees(Math.atan(centerTanX));
        cv.centerTyDeg = Math.toDegrees(Math.atan(centerTanY));
    }

    private static double tagHeightInches(LLResultTypes.FiducialResult tag) {
        Pose3D pose = tag.getTargetPoseRobotSpace();
        if (pose == null) {
            return Double.NaN;
        }
        Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
        if (p.x == 0 && p.y == 0 && p.z == 0) {
            return Double.NaN;
        }
        return p.z;
    }

    private ClusterView pickUpCell(List<ClusterView> clusters) {
        if (clusters.isEmpty()) {
            return null;
        }

        ClusterView byHeight = null;
        boolean allMeasured = true;
        for (ClusterView cv : clusters) {
            if (Double.isNaN(cv.heightIn)) {
                allMeasured = false;
            } else if (cv.heightIn >= VisionConstants.UP_CELL_MIN_HEIGHT_IN
                    && (byHeight == null || cv.heightIn > byHeight.heightIn)) {
                byHeight = cv;
            }
        }
        if (byHeight != null) {
            upCellConfirmed = true;
            return byHeight;
        }
        if (allMeasured) {
            return null;
        }

        ClusterView highest = null;
        for (ClusterView cv : clusters) {
            if (highest == null || cv.centerTyDeg > highest.centerTyDeg) {
                highest = cv;
            }
        }
        upCellConfirmed = clusters.size() >= 2;
        return highest;
    }

    public boolean hasTarget() {
        return target != null;
    }

    public boolean isUpCellConfirmed() {
        return upCellConfirmed;
    }

    public int getTargetClusterId() {
        return target != null ? target.baseId : -1;
    }

    public double getTx() {
        return target != null ? target.centerTxDeg : 0.0;
    }

    public double getTy() {
        return target != null ? target.centerTyDeg : 0.0;
    }

    public boolean isAligned() {
        return hasTarget() && Math.abs(getTx()) <= VisionConstants.ALIGN_TOLERANCE_DEG;
    }

    public double getAlignTurnPower() {
        if (!hasTarget() || isAligned()) {
            return 0.0;
        }
        double turn = VisionConstants.ALIGN_DIRECTION * VisionConstants.ALIGN_KP * getTx();

        if (Math.abs(turn) < VisionConstants.ALIGN_MIN_POWER) {
            turn = Math.copySign(VisionConstants.ALIGN_MIN_POWER, turn);
        }

        double max = VisionConstants.ALIGN_MAX_POWER;
        return Math.max(-max, Math.min(max, turn));
    }

    public List<Integer> getVisibleIds() {
        return new ArrayList<>(visibleIds);
    }
}