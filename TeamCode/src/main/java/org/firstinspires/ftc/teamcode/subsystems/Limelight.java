package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.auto.config.Localizer;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Optional;

@Config
public final class Limelight {
    public static volatile double CAMERA_HEIGHT_IN = 5.51;
    public static volatile double CAMERA_FORWARD_IN = 8.98;
    public static volatile double CAMERA_LEFT_IN = -0.47;
    public static volatile double CAMERA_PITCH_DEG = 0;
    public static volatile double CAMERA_YAW_DEG = 0;
    public static volatile int DETECTOR_PIPELINE = 1;
    public static volatile long MAX_FRAME_AGE = 250;

    public enum Ball {
        POLLEN(1.4), NECTAR(1.8);

        public final double radius;

        Ball(double radius) {
            this.radius = radius;
        }

        public static Optional<Ball> fromLabel(String label) {
            if (label.toLowerCase().contains("yellow")) {
                return Optional.of(POLLEN);
            } else if (label.toLowerCase().contains("nectar")) {
                return Optional.of(NECTAR);
            } else {
                return Optional.empty();
            }
        }
    }

    public static final class Detection {
        public final Ball type;
        public final String label;
        public final Vector2d fieldPosition;

        private Detection(Ball type, String label, Vector2d fieldPosition) {
            this.type = type;
            this.label = label;
            this.fieldPosition = fieldPosition;
        }
    }

    private final Limelight3A camera;
    private final Localizer localizer;
    private final Telemetry telemetry;
    private LLResult lastProcessedResult;
    private String frameStatus = "Stopped";
    private List<LLResultTypes.DetectorResult> rawTargets = Collections.emptyList();
    private List<Detection> detections = Collections.emptyList();

    public Limelight(Limelight3A camera, Localizer localizer, Telemetry telemetry) {
        this.camera = camera;
        this.localizer = localizer;
        this.telemetry = telemetry;
    }

    public void start() {
        camera.pipelineSwitch(DETECTOR_PIPELINE);
        camera.start();
    }

    public void stop() {
        camera.stop();
        rawTargets = Collections.emptyList();
        rejectFrame("Stopped");
    }

    public List<Detection> getDetections() {
        if (!camera.isRunning()) {
            rawTargets = Collections.emptyList();
            return rejectFrame("Stopped");
        }

        LLResult frame = camera.getLatestResult();
        if (frame == null) {
            rawTargets = Collections.emptyList();
            return rejectFrame("Waiting for a frame");
        }

        rawTargets = frame.getDetectorResults();
        if (!frame.isValid()) {
            return rejectFrame("No valid targets in frame");
        }
        long frameAge = frame.getStaleness();

        if (frameAge > MAX_FRAME_AGE) {
            return rejectFrame("Stale frame (" + frameAge + " ms)");
        }

        if (frame.getPipelineIndex() != DETECTOR_PIPELINE) {
            return rejectFrame("Pipeline " + frame.getPipelineIndex() + ", expected " + DETECTOR_PIPELINE);
        }

        if (frame == lastProcessedResult) {
            return detections;
        }

        Pose2d robotPose = localizer.getPose();
        List<Detection> found = new ArrayList<>();

        for (LLResultTypes.DetectorResult target : rawTargets) {
            String label = target.getClassName();
            Optional<Ball> ball = Ball.fromLabel(label);

            if (!ball.isPresent()) {
                continue;
            }

            Ball type = ball.get();
            double tx = -target.getTargetXDegrees();
            double ty = -target.getTargetYDegrees();
            project(robotPose, type, tx, ty)
                    .ifPresent(position -> found.add(new Detection(type, label, position)));
        }

        detections = Collections.unmodifiableList(found);
        lastProcessedResult = frame;
        frameStatus = "Detector frame received";
        return detections;
    }

    private List<Detection> rejectFrame(String status) {
        frameStatus = status;
        detections = Collections.emptyList();
        lastProcessedResult = null;
        return detections;
    }

    public static Optional<Vector2d> project(Pose2d robotPose, Ball type, double txDeg, double tyDeg) {
        double left = -Math.tan(Math.toRadians(txDeg));
        double up = Math.tan(Math.toRadians(tyDeg));
        double pitch = Math.toRadians(CAMERA_PITCH_DEG);
        double forward = Math.cos(pitch) - up * Math.sin(pitch);
        double vertical = Math.sin(pitch) + up * Math.cos(pitch);

        if (Math.abs(vertical) < 1e-6) {
            return Optional.empty();
        }

        double scale = (type.radius - CAMERA_HEIGHT_IN) / vertical;
        if (!Double.isFinite(scale) || scale <= 0) {
            return Optional.empty();
        }

        Vector2d fromLens = Rotation2d.fromDouble(Math.toRadians(CAMERA_YAW_DEG))
                .times(new Vector2d(scale * forward, scale * left));
        Vector2d fromRobot = fromLens.plus(new Vector2d(CAMERA_FORWARD_IN, CAMERA_LEFT_IN));
        Vector2d field = robotPose.position.plus(robotPose.heading.times(fromRobot));

        if (!Double.isFinite(field.x) || !Double.isFinite(field.y)) {
            return Optional.empty();
        }

        return Optional.of(field);
    }

    public void updateTelemetry() {
        updateTelemetry(getDetections());
    }

    public void updateTelemetry(List<Detection> detections) {
        telemetry.addData("Limelight", frameStatus);
        telemetry.addData("Ball positions", detections.size());
        telemetry.addData("Raw detections", rawTargets.size());

        for (int i = 0; i < rawTargets.size(); i++) {
            LLResultTypes.DetectorResult target = rawTargets.get(i);
            telemetry.addData("Detection " + (i + 1), "%s  tx %.2f  ty %.2f",
                    target.getClassName(), target.getTargetXDegrees(), target.getTargetYDegrees());
        }

        for (int i = 0; i < detections.size(); i++) {
            Detection ball = detections.get(i);
            telemetry.addData("Ball " + (i + 1), "%s  X %.1f  Y %.1f",
                    ball.label, ball.fieldPosition.x, ball.fieldPosition.y);
        }
    }
}
