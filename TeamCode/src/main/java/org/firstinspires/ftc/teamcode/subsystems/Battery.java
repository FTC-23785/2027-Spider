package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

public class Battery {
    public static final double NOMINAL_VOLTAGE = 11.5;
    public static final double BROWNOUT_VOLTAGE = 9.0;
    public static final double BROWNOUT_SCALE = 0.6;
    public static final double UPDATE_INTERVAL_MS = 250;
    public static final double FILTER_GAIN = 0.2;

    private static Battery instance;

    private final HardwareMap hardwareMap;
    private final ElapsedTime timer = new ElapsedTime();
    private double filteredVoltage;

    private Battery(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        filteredVoltage = readVoltage();
        timer.reset();
    }

    public static Battery getInstance(HardwareMap hardwareMap) {
        instance = new Battery(hardwareMap);
        return instance;
    }

    public static Battery get() {
        return instance;
    }

    private double readVoltage() {
        double min = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double v = sensor.getVoltage();
            if (v > 0) {
                min = Math.min(min, v);
            }
        }
        return min == Double.POSITIVE_INFINITY ? NOMINAL_VOLTAGE : min;
    }

    public void update() {
        if (timer.milliseconds() >= UPDATE_INTERVAL_MS) {
            filteredVoltage += FILTER_GAIN * (readVoltage() - filteredVoltage);
            timer.reset();
        }
    }

    public double getVoltage() {
        return filteredVoltage;
    }

    public double compensate(double power) {
        return Range.clip(power * NOMINAL_VOLTAGE / filteredVoltage, -1.0, 1.0);
    }

    public double limit(double power) {
        return filteredVoltage < BROWNOUT_VOLTAGE ? power * BROWNOUT_SCALE : power;
    }
}