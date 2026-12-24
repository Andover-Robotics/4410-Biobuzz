package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.auto.config.Localizer;

@Config
public class Turret {
    public final Vector2d leftTarget;
    public final Vector2d rightTarget;
    private Vector2d aimPoint;
    
    private final Vector2d shooterOffset;

    public final double lowLimit;
    public final double highLimit;
    
    public final double[] angles;
    public final double[] servoPositions;

    private boolean manual = false;
    private double manualPosition = 0;
    
    private final Telemetry telemetry;
    private final Localizer localizer;
    private final ServoEx servo;

    private double distancetoGoalRaw;
    private double distanceToGoal;
    private double distanceToGoalRate;
    private double angleToGoal;
    private double targetPosition;
    private double adjustable;
    private boolean outOfRange;

    public double stillVelocityTolerance = Double.POSITIVE_INFINITY;
    private boolean still = false;

    public Turret(
            Vector2d leftTarget,
            Vector2d rightTarget,
            Vector2d shooterOffset,
            double lowLimit,
            double highLimit,
            Telemetry telemetry, 
            Localizer localizer, 
            ServoEx servo,
            double[] angles,
            double[] servoPositions
    ) {
        this.leftTarget = leftTarget;
        this.rightTarget = rightTarget;
        this.shooterOffset = shooterOffset;

        this.lowLimit = lowLimit;
        this.highLimit = highLimit;
        
        this.telemetry = telemetry;
        this.localizer = localizer;
        
        this.servo = servo;
        
        this.angles = angles;
        this.servoPositions = servoPositions;
    }

    public void periodic(PoseVelocity2d robotVelocity) {
        outOfRange = false;

        double requestedPosition = calculateTargetPositionDegrees(robotVelocity);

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
                    || (servoPosition < 0 || servoPosition > 1)
                    || (distancetoGoalRaw < Shooter.minDistance || distancetoGoalRaw > Shooter.maxDistance);
        }

        if (manual) {
            servo.set(servoPosition);
        }
    }

    public void updateTelemetry() {
        telemetry.addData("Turret/Out of range", outOfRange);
        if (!manual && aimPoint != null) {
            telemetry.addData("Turret/Goal distance", distanceToGoal);
            telemetry.addData("Turret/Goal distance rate", distanceToGoalRate);
        }
    }

    private double calculateTargetPositionDegrees(PoseVelocity2d robotVelocity) {
        if (manual) {
            aimPoint = new Vector2d(0, 0);
            distanceToGoalRate = 0;
            distanceToGoal = 0;
            angleToGoal = 0;
            return manualPosition;
        }

        Pose2d robotPose = localizer.getPose();
        Vector2d rotatedShooterOffset = robotPose.heading.times(shooterOffset);
        aimPoint = getAimPoint(robotPose.position);
        Vector2d delta = aimPoint.minus(robotPose.position.plus(rotatedShooterOffset));

        Vector2d fieldVelocity = robotPose.heading.times(robotVelocity.linearVel);
        Vector2d shooterVelocity = fieldVelocity.plus(
                new Vector2d(-rotatedShooterOffset.y, rotatedShooterOffset.x).times(robotVelocity.angVel));

        double range = delta.norm();
        distanceToGoalRate = range > 1e-9 ? -delta.dot(shooterVelocity) / range: 0;

        distancetoGoalRaw = delta.norm();

        if (fieldVelocity.norm() > 1e-2) {
            delta = applyVelocityCompensation(fieldVelocity, delta);
        }

        still = fieldVelocity.norm() < stillVelocityTolerance;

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

    private static Vector2d applyVelocityCompensation(
            Vector2d fieldVelocity,
            Vector2d uncompensatedDelta
    ) {
        Vector2d compensatedDelta = uncompensatedDelta;
        for (int i = 0; i < 10; i++) {
            double flightTime = Shooter.getFlightTime(compensatedDelta.norm());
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

    private double angleToServoPosition(double angleDegrees) {
        double angleRange = angles[1] - angles[0];
        if (Math.abs(angleRange) < 1e-9) {
            return servoPositions[0];
        }

        double interpolation = (angleDegrees - angles[0]) / angleRange;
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

    public double getDistanceToGoalRate() {
        return distanceToGoalRate;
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

    public boolean isStill() {
        return still;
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
