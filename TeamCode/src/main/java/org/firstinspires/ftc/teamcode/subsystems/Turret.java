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
    public static Vector2d leftTarget = new Vector2d(-12, -14);
    public static Vector2d rightTarget = new Vector2d(12, -11.5);
    private Vector2d aimPoint;

    public static double shooterOffsetX = -0.726;
    public static double shooterOffsetY = 0;

    public static double lowLimitDegrees = -5;
    public static double highLimitDegrees = 310;

    public static double minDistance = 20;

    public static double[] angles = new double[] {0, 90};
    public static double[] servoPositions = new double[] {0.03, 0.31};

    public static boolean manual = false;
    public static double manualPositionDegrees = 0;

    public static boolean velocityCompensation = true;

    private final Telemetry telemetry;
    private final Localizer localizer;
    private final ServoEx servo1;
    private final ServoEx servo2;

    private double distancetoGoalRaw;
    private double distanceToGoal;
    private double distanceToGoalRate;
    private double angleToGoal;
    private double targetPositionDegrees;
    private boolean outOfRange;
    private double adjustableDegrees;

    public double stillVelocityTolerance = Double.POSITIVE_INFINITY;
    private boolean still = false;

    public Turret(Telemetry telemetry, Localizer localizer, ServoEx servo1, ServoEx servo2) {
        this.telemetry = telemetry;
        this.localizer = localizer;
        this.servo1 = servo1;
        this.servo2 = servo2;
    }

    public void periodic(PoseVelocity2d robotVelocity) {
        outOfRange = false;

        double requestedPositionDegrees = calculateTargetPositionDegrees(robotVelocity);

        if (!manual) {
            requestedPositionDegrees = targetPositionDegrees + Math.IEEEremainder(
                    requestedPositionDegrees - targetPositionDegrees, 360.0);
            targetPositionDegrees = clampToLimits(requestedPositionDegrees);
        } else {
            targetPositionDegrees = requestedPositionDegrees;
        }

        double servoPosition = angleToServoPosition(targetPositionDegrees);

        if (manual) {
            outOfRange = false;
        } else {
            outOfRange = outOfRange
                    || (Math.abs(Math.IEEEremainder(requestedPositionDegrees - targetPositionDegrees, 360.0)) > 1e-6)
                    || (servoPosition < 0 || servoPosition > 1)
                    || (distancetoGoalRaw < Shooter.minDistance || distancetoGoalRaw > Shooter.maxDistance);
        }

        if (manual || distanceToGoal > minDistance) {
            servo1.set(servoPosition);
            servo2.set(servoPosition);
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
            return manualPositionDegrees;
        }

        Pose2d robotPose = localizer.getPose();
        Vector2d shooterOffset = robotPose.heading.times(new Vector2d(shooterOffsetX, shooterOffsetY));
        aimPoint = getAimPoint(robotPose.position.x, robotPose.position.y);
        Vector2d delta = aimPoint.minus(robotPose.position.plus(shooterOffset));

        Vector2d fieldVelocity = robotPose.heading.times(robotVelocity.linearVel);
        Vector2d shooterVelocity = fieldVelocity.plus(
                new Vector2d(-shooterOffset.y, shooterOffset.x).times(robotVelocity.angVel));

        double range = delta.norm();
        distanceToGoalRate = range > 1e-9 ? -delta.dot(shooterVelocity) / range: 0;

        distancetoGoalRaw = delta.norm();

        if (velocityCompensation && fieldVelocity.norm() > 1e-9) {
            delta = applyVelocityCompensation(fieldVelocity, delta);
        }

        still = fieldVelocity.norm() < stillVelocityTolerance;

        distanceToGoal = delta.norm();
        angleToGoal = Math.IEEEremainder(Math.atan2(delta.y, delta.x) - robotPose.heading.toDouble(), 2 * Math.PI);

        return Math.IEEEremainder(adjustableDegrees - Math.toDegrees(angleToGoal), 360);
    }

    private Vector2d getAimPoint(double x, double y) {
        if (Math.abs(x) < 24) {
            outOfRange = true;
        }

        if (Math.abs(y) > 36) {
            outOfRange = true;
        }

        return x > 0 ? rightTarget : leftTarget;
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

    private static double clampToLimits(double positionDegrees) {
        double wrappedPosition = positionDegrees
                + 360.0 * Math.ceil((lowLimitDegrees - positionDegrees) / 360.0);

        if (wrappedPosition <= highLimitDegrees) {
            return wrappedPosition;
        }

        return Math.max(lowLimitDegrees, Math.min(highLimitDegrees, positionDegrees));
    }

    private static double angleToServoPosition(double angleDegrees) {
        double angleRange = angles[1] - angles[0];
        if (Math.abs(angleRange) < 1e-9) {
            return servoPositions[0];
        }

        double interpolation = (angleDegrees - angles[0]) / angleRange;
        return servoPositions[0]
                + interpolation * (servoPositions[1] - servoPositions[0]);
    }

    public double getTargetPositionDegrees() {
        return targetPositionDegrees;
    }

    public boolean isOutOfRange() {
        return outOfRange;
    }

    public double getServoPosition() {
        return servo1.get();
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
        return adjustableDegrees;
    }

    public Vector2d getAimPoint() {
        return aimPoint;
    }

    public void setAdjustable(double adjustableDegrees) {
        this.adjustableDegrees = adjustableDegrees;
    }

    public void changeAdjustable(double delta) {
        adjustableDegrees += delta;
    }

    public boolean isStill() {
        return still;
    }
}
