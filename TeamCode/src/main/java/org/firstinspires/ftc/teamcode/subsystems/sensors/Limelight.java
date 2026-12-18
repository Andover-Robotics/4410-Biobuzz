package org.firstinspires.ftc.teamcode.subsystems.sensors;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.BooleanDebouncer;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;

import java.util.Collections;
import java.util.List;

@Config
public class Limelight {
    public enum Alliance {
        RED(0),
        BLUE(1);

        private final int pipeline;

        Alliance(int pipeline) {
            this.pipeline = pipeline;
        }

        public int getPipeline() {
            return pipeline;
        }
    }

    public static class TrackedTag {
        public final int id;
        public final double x;
        public final double y;
        public final double nanoTime;

        public TrackedTag(int id, double x, double y, double nanoTime) {
            this.id = id;
            this.x = x;
            this.y = y;
            this.nanoTime = nanoTime;
        }
    }

    public static double hiveUpVelocityTolerance = 0.2;
    public static double hiveUpDebounceTime = 100;
    public static double tipVelocityTolerance = 0.2;
    public static double tipDebounceTime = 100;
    public static double velocityFilterTimeConstant = 50;

    private final Telemetry telemetry;
    private final Limelight3A limelight;
    private final Turret turret;
    private final AprilTagLibrary hiveLibrary = AprilTagGameDatabase.getBioBuzzTagLibrary();
    private final BooleanDebouncer hiveUpDebouncer = new BooleanDebouncer();
    private final BooleanDebouncer tipDebouncer = new BooleanDebouncer();

    public static Alliance alliance = Alliance.RED;
    private TrackedTag previousTag;
    private double previousResultTimeStamp = -1;

    private boolean hiveDetected = false;

    private double centerSpeed = Double.NaN;
    private double rawCenterSpeed = Double.NaN;
    private double filteredVelocityX;
    private double filteredVelocityY;

    public Limelight(Telemetry telemetry, Limelight3A limelight, Turret turret) {
        this.telemetry = telemetry;
        this.limelight = limelight;
        this.turret = turret;
        reset();
    }

    private LLResultTypes.FiducialResult findTag(List<LLResultTypes.FiducialResult> detections) {
        if (detections == null) {
            return null;
        }

        LLResultTypes.FiducialResult fallback = null;

        for (LLResultTypes.FiducialResult tag : detections) {
            if (tag == null) {
                continue;
            }

            AprilTagClusterMetadata cluster = hiveLibrary.lookupCluster(tag.getFiducialId());
            double x = tag.getTargetXDegrees();
            double y = tag.getTargetYDegrees();

            if (cluster == null
                    || !cluster.shortName.startsWith(alliance.name() + " ")
                    || !Double.isFinite(x)
                    || !Double.isFinite(y)) {
                continue;
            }

            if (previousTag != null && tag.getFiducialId() == previousTag.id) {
                return tag;
            }

            if (fallback == null) {
                fallback = tag;
            }
        }

        return fallback;
    }

    public void periodic() {
        LLResult result = limelight.getLatestResult();
        if (result == null) {
            return;
        }

        double resultTimestamp = result.getTimestamp();
        if (resultTimestamp == previousResultTimeStamp) {
            return;
        }
        previousResultTimeStamp = resultTimestamp;
        long frameNanoTime = System.nanoTime();

        List<LLResultTypes.FiducialResult> detections = result.isValid()
                ? result.getFiducialResults()
                : Collections.emptyList();

        LLResultTypes.FiducialResult tag = findTag(detections);

        hiveDetected = tag != null;

        if (tag != null && previousTag != null && tag.getFiducialId() == previousTag.id) {
            double deltaTime = (frameNanoTime - previousTag.nanoTime) * 1e-9;
            double currentX = tag.getTargetXDegrees();
            double currentY = tag.getTargetYDegrees();

            double velocityX = (currentX - previousTag.x) / deltaTime;
            double velocityY = (currentY - previousTag.y) / deltaTime;
            rawCenterSpeed = Math.hypot(velocityX, velocityY);

            double alpha = Double.isFinite(velocityFilterTimeConstant) && velocityFilterTimeConstant > 0
                    ? -Math.expm1(-deltaTime * 1000 / velocityFilterTimeConstant) : 1;

            filteredVelocityX += alpha * (velocityX - filteredVelocityX);
            filteredVelocityY += alpha * (velocityY - filteredVelocityY);

            if (filteredVelocityY > 0) {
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

        previousTag = tag != null
                ? new TrackedTag(tag.getFiducialId(), tag.getTargetXDegrees(), tag.getTargetYDegrees(), frameNanoTime)
                : null;
    }

    public void reset() {
        LLResult latest = limelight.getLatestResult();
        previousResultTimeStamp = latest != null ? latest.getTimestamp() : -1;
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

    public void init() {
        limelight.start();
        limelight.setPollRateHz(120);
        limelight.pipelineSwitch(alliance.getPipeline());
    }

    public void updateTelemetry() {
        telemetry.addData("Limelight/Alliance", alliance);
        telemetry.addData("Limelight/Hive detected", isHiveDetected());
        telemetry.addData("Limelight/Hive up", isHiveUp());
        telemetry.addData("Limelight/Hive tipping", isTipping());
        telemetry.addData("Limelight/Hive speed", centerSpeed);
        telemetry.addData("Limelight/Hive raw speed", rawCenterSpeed);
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