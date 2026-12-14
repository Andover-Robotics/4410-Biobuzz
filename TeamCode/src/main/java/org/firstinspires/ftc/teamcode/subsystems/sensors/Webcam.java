package org.firstinspires.ftc.teamcode.subsystems.sensors;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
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
    public enum Alliance {
        RED,
        BLUE
    }

    public static double hiveUpVelocityTolerance = 5;
    public static double hiveUpDebounceTime = 100;
    public static double tipVelocityTolerance = 5;
    public static double tipDebounceTime = 100;
    public static double velocityFilterTimeConstant = 50;

    private final Telemetry telemetry;
    private final AprilTagProcessor aprilTagProcessor;
    private final Turret turret;
    private final AprilTagLibrary hiveLibrary = AprilTagGameDatabase.getBioBuzzTagLibrary();
    private final BooleanDebouncer hiveUpDebouncer = new BooleanDebouncer();
    private final BooleanDebouncer tipDebouncer = new BooleanDebouncer();

    public static Alliance alliance = Alliance.BLUE;
    private AprilTagSingleDetection previousTag;
    private long resetNanoTime;

    private boolean hiveDetected = false;

    private double centerSpeed = Double.NaN;
    private double rawCenterSpeed = Double.NaN;
    private double filteredVelocityX;
    private double filteredVelocityY;

    public Webcam(Telemetry telemetry, AprilTagProcessor aprilTagProcessor, Turret turret) {
        this.telemetry = telemetry;
        this.aprilTagProcessor = aprilTagProcessor;
        this.turret = turret;
        reset();
    }

    private AprilTagSingleDetection findTag(List<AprilTagDetection> detections) {
        AprilTagSingleDetection fallback = null;

        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagSingleDetection)) {
                continue;
            }

            AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;

            AprilTagClusterMetadata cluster = hiveLibrary.lookupCluster(tag.id);
            if (cluster == null || !cluster.shortName.startsWith(alliance.name() + " ")
                    || tag.center == null
                    || !Double.isFinite(tag.center.x) || !Double.isFinite(tag.center.y)) {
                continue;
            }
            if (previousTag != null && tag.id == previousTag.id) {
                return tag;
            }

            if (fallback == null) {
                fallback = tag;
            }
        }

        return fallback;
    }

    public void periodic() {
        List<AprilTagDetection> detections = aprilTagProcessor.getFreshDetections();
        if (detections == null) {
            return;
        }

        if (!detections.isEmpty() && detections.get(0).frameAcquisitionNanoTime <= resetNanoTime) {
            return;
        }

        AprilTagSingleDetection tag = findTag(detections);

        if (tag != null && previousTag != null) {
            if (tag.frameAcquisitionNanoTime <= previousTag.frameAcquisitionNanoTime) {
                return;
            }
        }

        hiveDetected = tag != null;

        if (tag != null && previousTag != null && tag.id == previousTag.id) {
            double deltaTime = (tag.frameAcquisitionNanoTime - previousTag.frameAcquisitionNanoTime)
                    * 1e-9;
            double velocityX = (tag.center.x - previousTag.center.x) / deltaTime;
            double velocityY = (tag.center.y - previousTag.center.y) / deltaTime;
            rawCenterSpeed = Math.hypot(velocityX, velocityY);

            double alpha = Double.isFinite(velocityFilterTimeConstant)
                    && velocityFilterTimeConstant > 0
                    ? -Math.expm1(-deltaTime * 1000 / velocityFilterTimeConstant) : 1;
            filteredVelocityX += alpha * (velocityX - filteredVelocityX);
            filteredVelocityY += alpha * (velocityY - filteredVelocityY);

            if (filteredVelocityY < 0) {
                centerSpeed = 0;
            } else {
                centerSpeed = Math.hypot(filteredVelocityX, filteredVelocityY);
            }
        } else {
            resetVelocity();
        }

        hiveUpDebouncer.periodic(
                turret.isStill() && centerSpeed < hiveUpVelocityTolerance,
                hiveUpDebounceTime, 0
        );

        tipDebouncer.periodic(
                turret.isStill() && (tag == null || (Double.isFinite(centerSpeed) && centerSpeed > tipVelocityTolerance)),
                tipDebounceTime, 0
        );

        previousTag = tag;
    }

    public void reset() {
        resetNanoTime = System.nanoTime();
        aprilTagProcessor.getFreshDetections();
        previousTag = null;
        hiveDetected = false;
        resetVelocity();
        hiveUpDebouncer.reset();
        tipDebouncer.reset();
    }

    private void resetVelocity() {
        centerSpeed = Double.NaN;
        rawCenterSpeed = Double.NaN;
        filteredVelocityX = 0;
        filteredVelocityY = 0;
    }

    public void updateTelemetry() {
        telemetry.addData("Webcam/Alliance", alliance);
        telemetry.addData("Webcam/Hive detected", isHiveDetected());
        telemetry.addData("Webcam/Hive up", isHiveUp());
        telemetry.addData("Webcam/Hive tipping", isTipping());
        telemetry.addData("Webcam/Hive speed", centerSpeed);
        telemetry.addData("Webcam/Hive raw speed", rawCenterSpeed);
    }

    public boolean isHiveDetected() {
        return hiveDetected;
    }

    public boolean isHiveUp() {
        return hiveUpDebouncer.getState();
    }

    public boolean isTipping() {
        return tipDebouncer.getState();
    }

    public double getCenterSpeed() {
        return centerSpeed;
    }

    public double getRawCenterSpeed() {
        return rawCenterSpeed;
    }
}
