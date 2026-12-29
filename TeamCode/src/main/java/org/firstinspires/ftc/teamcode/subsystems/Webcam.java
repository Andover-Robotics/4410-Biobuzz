package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.concurrent.TimeUnit;

@Config
public final class Webcam {
    public static volatile double CAMERA_PITCH_DEG = 31.233;

    public static volatile double CAMERA_EXPOSURE = 1000.0 / 120.0;
    public static volatile double CAMERA_GAIN = 1;
    public static volatile double INVISIBLE_MAX_TIME = 200;

    private final AprilTagProcessor processor;
    private final VisionPortal portal;
    private AprilTagClusterDetection currentHive;
    private double height = Double.NaN;

    public final ElapsedTime invisibleTimer = new ElapsedTime();

    private boolean cameraInitialized = false;

    public Webcam(WebcamName camera) {
        processor = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();

        portal = VisionPortal.easyCreateWithDefaults(camera, processor);
    }

    public VisionPortal.CameraState getCameraState() {
        return portal.getCameraState();
    }

    public VisionPortal getVisionPortal() {
        return portal;
    }

    public CameraStreamSource getStreamSource() {
        return portal;
    }

    public void periodic() {
        String alliancePrefix = Bot.ALLIANCE.name() + " ";
        AprilTagClusterDetection selected = null;

        if (getCameraState() == VisionPortal.CameraState.STREAMING) {
            if (!cameraInitialized) {
                ExposureControl exposureControl = portal.getCameraControl(ExposureControl.class);
                GainControl gainControl = portal.getCameraControl(GainControl.class);

                if (exposureControl != null && (exposureControl.getMode() == ExposureControl.Mode.Manual
                        || exposureControl.setMode(ExposureControl.Mode.Manual))) {
                    exposureControl.setExposure((int) (CAMERA_EXPOSURE * 1000), TimeUnit.MICROSECONDS);

                    if (gainControl != null) {
                        gainControl.setGain(
                                (int) Math.round(gainControl.getMinGain() + CAMERA_GAIN * (gainControl.getMaxGain()
                                        - gainControl.getMinGain())));
                    }
                }

                cameraInitialized = true;
            }

            for (AprilTagDetection detection : processor.getDetections()) {
                if (!(detection instanceof AprilTagClusterDetection) || detection.ftcPose == null) {
                    continue;
                }
                AprilTagClusterDetection hive = (AprilTagClusterDetection) detection;
                if (!hive.metadata.shortName.startsWith(alliancePrefix)
                        || !Double.isFinite(hive.ftcPose.range)
                        || !Double.isFinite(hive.ftcPose.bearing)
                        || !Double.isFinite(hive.ftcPose.elevation)) {
                    continue;
                }

                if (hasTarget() && hive.metadata == currentHive.metadata) {
                    selected = hive;
                    break;
                }

                if (selected == null) {
                    selected = hive;
                }
            }
        }

        currentHive = selected;

        if (hasTarget()) {
            double forward = getRange() * Math.cos(Math.toRadians(getTx()));
            double up = forward * Math.tan(Math.toRadians(getTy()));

            double pitch = Math.toRadians(CAMERA_PITCH_DEG);
            height = forward * Math.sin(pitch) + up * Math.cos(pitch);

            invisibleTimer.reset();
        } else {
            if (invisibleTimer.milliseconds() > INVISIBLE_MAX_TIME) {
                height = Double.NaN;
            }
        }
    }

    public boolean hasTarget() {
        return currentHive != null;
    }

    public String getHiveName() {
        return hasTarget() ? currentHive.metadata.shortName : null;
    }

    public double getTx() {
        return hasTarget() ? -currentHive.ftcPose.bearing : Double.NaN;
    }

    public double getTy() {
        return hasTarget() ? currentHive.ftcPose.elevation : Double.NaN;
    }

    public double getRange() {
        return hasTarget() ? currentHive.ftcPose.range : Double.NaN;
    }

    public double getHeight() {
        return height;
    }

    public void close() {
        currentHive = null;
        height = Double.NaN;
        portal.close();
    }
}
