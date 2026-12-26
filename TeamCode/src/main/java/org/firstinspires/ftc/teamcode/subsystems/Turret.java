package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.auto.config.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.DashboardConfig.Tunable;

public class Turret {
    private final Vector2d leftTarget;
    private final Vector2d rightTarget;
    private Vector2d aimPoint;
    
    private final Vector2d shooterOffset;

    @Tunable private double lowLimit;
    @Tunable private double highLimit;
    @Tunable private double minDistance;
    @Tunable private double maxDistance;
    
    @Tunable private final double[] angles;
    @Tunable private final double[] servoPositions;

    @Tunable private boolean manual = false;
    @Tunable private double manualPosition = 0;
    
    private final Telemetry telemetry;
    private final String telemetryPrefix;
    private final Localizer localizer;
    private final ServoEx servo1;
    private final ServoEx servo2;
    private final InterpLUT flightTimeLookupTable;

    private double distanceToGoal;
    private double angleToGoal;
    private double targetPosition;
    private double adjustable;
    private boolean outOfRange;

    public Turret(
            String telemetryPrefix,
            Telemetry telemetry,
            Vector2d leftTarget,
            Vector2d rightTarget,
            Vector2d shooterOffset,
            double lowLimit,
            double highLimit,
            double minDistance,
            double maxDistance,
            Localizer localizer, 
            ServoEx servo1,
            ServoEx servo2,
            double[] angles,
            double[] servoPositions,
            InterpLUT flightTimeLookupTable
    ) {
        this.telemetryPrefix = telemetryPrefix;
        this.telemetry = telemetry;
        this.leftTarget = leftTarget;
        this.rightTarget = rightTarget;
        this.shooterOffset = shooterOffset;

        this.lowLimit = lowLimit;
        this.highLimit = highLimit;
        this.minDistance = minDistance;
        this.maxDistance = maxDistance;
        
        this.localizer = localizer;
        
        this.servo1 = servo1;
        this.servo2 = servo2;
        
        this.angles = angles;
        this.servoPositions = servoPositions;
        this.flightTimeLookupTable = flightTimeLookupTable;
    }

    public void periodic(PoseVelocity2d robotVelocity) {
        outOfRange = false;

        double requestedPosition = calculateTargetPosition(robotVelocity);

        if (!manual) {
            requestedPosition = targetPosition + Math.IEEEremainder(
                    requestedPosition - targetPosition, 360.0);
            targetPosition = clampToLimits(requestedPosition);
        } else {
            targetPosition = requestedPosition;
        }

        double servoPosition = angleToServoPosition(targetPosition);

        if (manual) {
            outOfRange = false;
        } else {
            outOfRange = outOfRange
                    || (Math.abs(Math.IEEEremainder(requestedPosition - targetPosition, 360.0)) > 1e-6)
                    || (servoPosition < 0 || servoPosition > 1);
        }

        if (manual) {
            servo1.set(servoPosition);
            servo2.set(servoPosition);
        }
    }

    public void updateTelemetry() {
        String prefix = telemetryPrefix.isEmpty() ? "Turret/" : telemetryPrefix + "/Turret ";
        telemetry.addData(prefix + "Out of range", outOfRange);
        if (!manual && aimPoint != null) {
            telemetry.addData(prefix + "Goal distance", distanceToGoal);
        }
    }

    private double calculateTargetPosition(PoseVelocity2d robotVelocity) {
        if (manual) {
            aimPoint = new Vector2d(0, 0);
            distanceToGoal = 0;
            angleToGoal = 0;
            return manualPosition;
        }

        Pose2d robotPose = localizer.getPose();
        Vector2d rotatedShooterOffset = robotPose.heading.times(shooterOffset);
        aimPoint = getAimPoint(robotPose.position);
        Vector2d delta = aimPoint.minus(robotPose.position.plus(rotatedShooterOffset));
        double uncompensatedDistance = delta.norm();
        outOfRange = outOfRange || uncompensatedDistance < minDistance
                || uncompensatedDistance > maxDistance;

        Vector2d fieldVelocity = robotPose.heading.times(robotVelocity.linearVel);

        if (fieldVelocity.norm() > 1e-2) {
            delta = applyVelocityCompensation(fieldVelocity, delta);
        }

        distanceToGoal = delta.norm();
        angleToGoal = Math.IEEEremainder(Math.atan2(delta.y, delta.x) - robotPose.heading.toDouble(), 2 * Math.PI);

        return Math.IEEEremainder(adjustable - Math.toDegrees(angleToGoal), 360);
    }

    private Vector2d getAimPoint(Vector2d robotPose) {
        if (Math.abs(robotPose.x) < 24 || Math.abs(robotPose.y) > 36) {
            outOfRange = true;
        }

        return robotPose.x > 0 ? rightTarget : leftTarget;
    }

    private Vector2d applyVelocityCompensation(
            Vector2d fieldVelocity,
            Vector2d uncompensatedDelta
    ) {
        Vector2d compensatedDelta = uncompensatedDelta;
        for (int i = 0; i < 10; i++) {
            double flightTime = getFlightTime(compensatedDelta.norm());
            compensatedDelta = uncompensatedDelta.minus(fieldVelocity.times(flightTime));
        }
        return compensatedDelta;
    }

    private double clampToLimits(double position) {
        double wrappedPosition = position
                + 360.0 * Math.ceil((lowLimit - position) / 360.0);

        if (wrappedPosition <= highLimit) {
            return wrappedPosition;
        }

        return Math.max(lowLimit, Math.min(highLimit, position));
    }

    private double angleToServoPosition(double angle) {
        double angleRange = angles[1] - angles[0];
        if (Math.abs(angleRange) < 1e-9) {
            return servoPositions[0];
        }

        double interpolation = (angle - angles[0]) / angleRange;
        return servoPositions[0]
                + interpolation * (servoPositions[1] - servoPositions[0]);
    }

    public double getTargetPosition() {
        return targetPosition;
    }

    public boolean isOutOfRange() {
        return outOfRange;
    }

    public double getDistanceToGoal() {
        return distanceToGoal;
    }

    public double getFlightTime(double distanceToGoal) {
        return flightTimeLookupTable.get(distanceToGoal);
    }

    public double getAngleToGoal() {
        return angleToGoal;
    }

    public double getAdjustable() {
        return adjustable;
    }

    public Vector2d getAimPoint() {
        return aimPoint;
    }

    public void setAdjustable(double adjustable) {
        this.adjustable = adjustable;
    }

    public void changeAdjustable(double delta) {
        adjustable += delta;
    }
    
    public void enableManual() {
        manual = true;
    }
    
    public void disableManual() {
        manual = false;
    }
    
    public void setManualPosition(double manualPosition) {
        this.manualPosition = manualPosition;
    }
}
