package org.firstinspires.ftc.teamcode.subsystems.sensors;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.dfrobot.HuskyLens;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.BooleanDebouncer;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;

@Config
public class Huskylens {
    public enum Alliance {
        RED(0),
        BLUE(0);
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

    public static double hiveUpVelocityTolerance = 0.200;
    public static double hiveUpDebounceTime = 150;
    public static double tipVelocityTolerance = 0.200;
    public static double tipDebounceTime = 150;
    public static double velocityFilterTimeConstant = 50;
    public static double minDeltaTime = 1e-3;

    private final Telemetry telemetry;
    private final HuskyLens huskyLens;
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
    private boolean ready = false;

    public Huskylens(Telemetry telemetry, HuskyLens huskyLens, Turret turret) {
        this.telemetry = telemetry;
        this.huskyLens = huskyLens;
        this.turret = turret;
        reset();
    }

    private HuskyLens.Block findTag(HuskyLens.Block[] detections) {
        if (detections == null) {
            return null;
        }

        HuskyLens.Block fallback = null;

        for (HuskyLens.Block block : detections) {
            if (block == null) {
                continue;
            }

            AprilTagClusterMetadata cluster = hiveLibrary.lookupCluster(block.id);
            double x = block.x;
            double y = block.y;

            if (cluster == null
                    || !cluster.shortName.startsWith(alliance.name() + " ")
                    || !Double.isFinite(x)
                    || !Double.isFinite(y)) {
                continue;
            }

            if (previousTag != null && block.id == previousTag.id) {
                return block;
            }

            if (fallback == null) {
                fallback = block;
            }
        }

        return fallback;
    }

    public void init() {
        ready = huskyLens.knock();
        if(ready){
            huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
        }
    }

    public void periodic() {
        if (!ready) {
            hiveDetected = false;
            return;
        }
        HuskyLens.Block[] blocks = huskyLens.blocks();
        HuskyLens.Block tag = findTag(blocks);

        long frameNanoTime = System.nanoTime();

        hiveDetected = tag != null;
        if(hiveDetected) {
            double currentX = tag.x;
            double currentY = tag.y;

            if (previousTag != null && tag.id == previousTag.id) {
                double deltaTime = (frameNanoTime - previousTag.nanoTime) * 1e-9;
                if(deltaTime >= minDeltaTime) {
                    double velocityX = (currentX - previousTag.x) / deltaTime;
                    double velocityY = (currentY - previousTag.y) / deltaTime;
                    rawCenterSpeed = Math.hypot(velocityX, velocityY);

                    double alpha = Double.isFinite(velocityFilterTimeConstant) && velocityFilterTimeConstant > 0
                            ? -Math.expm1(-deltaTime * 1000 / velocityFilterTimeConstant) : 1;

                    filteredVelocityX += alpha * (velocityX - filteredVelocityX);
                    filteredVelocityY += alpha * (velocityY - filteredVelocityY);

                    if (filteredVelocityY < 0) {
                        centerSpeed = 0;
                    } else {
                        centerSpeed = Math.hypot(filteredVelocityX, filteredVelocityY);
                    }
                }
            }
            previousTag = new TrackedTag(tag.id, tag.x, tag.y, frameNanoTime);
        }
        else {
            previousTag = null;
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
    }

    public void reset() {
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