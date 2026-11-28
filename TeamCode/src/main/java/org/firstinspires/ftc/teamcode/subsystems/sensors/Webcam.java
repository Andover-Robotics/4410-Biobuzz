package org.firstinspires.ftc.teamcode.subsystems.sensors;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.BooleanDebouncer;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

@Config
public class Webcam {
    public static double tipVelocityTolerance = 10.0;
    public static double hiveUpVelocityTolerance = 10.0;
    public static double tipDebounceTime = 50;
    public static double hiveUpDebounceTime = 50;

    private final Telemetry telemetry;
    private final AprilTagProcessor aprilTagProcessor;
    private final AprilTagLibrary hiveLibrary = AprilTagGameDatabase.getBioBuzzTagLibrary();
    private final BooleanDebouncer tipDebouncer = new BooleanDebouncer();
    private final BooleanDebouncer hiveUpDebouncer = new BooleanDebouncer();

    private String lockedClusterName;
    private AprilTagSingleDetection previousTag;
    private double centerSpeed = Double.NaN;

    public enum TipSide {
        AUDIENCE,
        AUDIENCE_OPPOSITE,
        NONE;

        public static TipSide getTipSideFromClusterName(String name) {
            switch (name) {
                case "RED AUDIENCE":
                case "BLUE AUDIENCE":
                    return AUDIENCE;
                case "RED SCORING":
                case "BLUE SCORING":
                    return AUDIENCE_OPPOSITE;
                default:
                    return NONE;
            }
        }
    }

    public Webcam(Telemetry telemetry, AprilTagProcessor aprilTagProcessor) {
        this.telemetry = telemetry;
        this.aprilTagProcessor = aprilTagProcessor;
    }

    private AprilTagSingleDetection findTag(List<AprilTagDetection> detections) {
        AprilTagSingleDetection fallback = null;

        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagSingleDetection)) {
                continue;
            }

            AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;

            if (tag.center == null || !Double.isFinite(tag.center.x) || !Double.isFinite(tag.center.y)) {
                continue;
            }
            if (previousTag != null && tag.id == previousTag.id) {
                return tag;
            }

            AprilTagClusterMetadata cluster = hiveLibrary.lookupCluster(tag.id);
            if (fallback == null && cluster != null
                    && (lockedClusterName == null || lockedClusterName.equals(cluster.shortName))) {
                fallback = tag;
                lockedClusterName = cluster.shortName;
            }
        }

        return fallback;
    }

    public void periodic() {
        List<AprilTagDetection> detections = aprilTagProcessor.getFreshDetections();
        if (detections == null) {
            return;
        }

        AprilTagSingleDetection tag = findTag(detections);

        if (tag != null && previousTag != null) {
            if (tag.frameAcquisitionNanoTime <= previousTag.frameAcquisitionNanoTime) {
                return;
            }
        }

        if (tag != null && previousTag != null && tag.id == previousTag.id) {
            double deltaTime = (tag.frameAcquisitionNanoTime - previousTag.frameAcquisitionNanoTime)
                    * 1e-9;
            centerSpeed = Math.hypot(tag.center.x - previousTag.center.x,
                    tag.center.y - previousTag.center.y) / deltaTime;
        } else {
            centerSpeed = Double.NaN;
        }

        hiveUpDebouncer.periodic(
                centerSpeed < hiveUpVelocityTolerance,
                hiveUpDebounceTime, 0);

        tipDebouncer.periodic(
                centerSpeed > tipVelocityTolerance || (previousTag != null && tag == null),
                tipDebounceTime, 0);

        previousTag = tag;
    }

    public void reset() {
        lockedClusterName = null;
        previousTag = null;
        centerSpeed = Double.NaN;
        hiveUpDebouncer.periodic(false, 0, 0);
        tipDebouncer.periodic(false, 0, 0);
    }

    public void updateTelemetry() {
        telemetry.addData("Webcam/Hive up", isHiveUp());
        telemetry.addData("Webcam/Tipping", isTipping());
        telemetry.addData("Webcam/Locked cluster", lockedClusterName);
        if (previousTag != null) {
            telemetry.addData("Webcam/Tag ID", previousTag.id);
            telemetry.addData("Webcam/Tag center", "%.1f, %.1f", previousTag.center.x, previousTag.center.y);
        }
        telemetry.addData("Webcam/Center speed", Double.isFinite(centerSpeed) ? centerSpeed : 0);
    }

    public boolean isHiveUp() {
        return hiveUpDebouncer.getState();
    }

    public boolean isTipping() {
        return tipDebouncer.getState();
    }
}
