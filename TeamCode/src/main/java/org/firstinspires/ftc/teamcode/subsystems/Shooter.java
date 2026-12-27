package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.subsystems.DashboardConfig.Tunable;
import org.firstinspires.ftc.teamcode.util.BooleanDebouncer;
import org.firstinspires.ftc.teamcode.util.CustomActions;

public class Shooter {
    @Tunable
    private double kP;
    @Tunable
    private double kI;
    @Tunable
    private double kD;
    @Tunable
    private double kF;
    @Tunable
    private double windupRange;

    @Tunable
    private double velocityTolerance;
    @Tunable
    private double inToleranceTime;
    @Tunable
    private double currentSampleInterval;

    @Tunable
    public boolean manual = false;
    @Tunable
    public double manualVelocity = 0;

    @Tunable
    private final double[] shootTimes;
    private final InterpLUT velocityLookupTable;

    private final Telemetry telemetry;
    private final String telemetryPrefix;
    private final MotorEx motor1;
    private final MotorEx motor2;
    private final VoltageSensor voltageSensor;
    private final PIDFController controller;
    private final Intake intake;
    private final Turret turret;
    private final BooleanDebouncer toleranceDebouncer = new BooleanDebouncer();
    private final ElapsedTime disconnectTimer = new ElapsedTime();

    private boolean enabled;
    private boolean usingPrimaryEncoder = true;
    private boolean shooterMotorDisconnected;

    private double targetVelocity;
    private double realVelocity;

    private boolean shooting;

    public Shooter(
            String telemetryPrefix,
            Telemetry telemetry,
            MotorEx motor1,
            MotorEx motor2,
            VoltageSensor voltageSensor,
            Intake intake,
            Turret turret,
            double kP,
            double kI,
            double kD,
            double kF,
            double windupRange,
            double velocityTolerance,
            double inToleranceTime,
            double currentSampleInterval,
            double[] shootTimes,
            InterpLUT velocityLookupTable
    ) {
        this.telemetryPrefix = telemetryPrefix;
        this.telemetry = telemetry;
        this.motor1 = motor1;
        this.motor2 = motor2;
        this.voltageSensor = voltageSensor;
        this.intake = intake;
        this.turret = turret;
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
        this.windupRange = windupRange;
        this.velocityTolerance = velocityTolerance;
        this.inToleranceTime = inToleranceTime;
        this.currentSampleInterval = currentSampleInterval;
        this.shootTimes = shootTimes.clone();
        this.velocityLookupTable = velocityLookupTable;

        this.motor1.setRunMode(Motor.RunMode.RawPower);
        this.motor2.setRunMode(Motor.RunMode.RawPower);
        this.motor2.setInverted(true);

        controller = new PIDFController(this.kP, this.kI, this.kD, this.kF);
    }

    public void periodic() {
        targetVelocity = requestedVelocity();
        updateMotorData();
        updateTolerance();

        if (!enabled) {
            setPower(0);
            return;
        }

        controller.setPIDF(kP, kI, kD, kF);
        controller.integrationControl.setIntegrationBounds(-windupRange, windupRange);
        double outputVoltage = controller.calculate(realVelocity, targetVelocity);

        setPower(outputVoltage / voltageSensor.getVoltage());
    }

    public void updateTelemetry() {
        String prefix = telemetryPrefix.isEmpty() ? "Shooter/" : telemetryPrefix + "/Shooter ";
        telemetry.addData(prefix + "Enabled", enabled);
        telemetry.addData(prefix + "Target velocity", targetVelocity);
        telemetry.addData(prefix + "Actual velocity", realVelocity);
        telemetry.addData(prefix + "In tolerance", inTolerance());
        telemetry.addData(prefix + "Encoder", usingPrimaryEncoder ? "PRIMARY" : "BACKUP");
        telemetry.addData(prefix + "Motor disconnect detected", shooterMotorDisconnected);
    }

    private double requestedVelocity() {
        if (manual) {
            return manualVelocity;
        }

        return velocityLookupTable.get(turret.getDistanceToGoal());
    }

    private void updateMotorData() {
        double primaryVelocity = motor1.getVelocity() / motor1.getCPR() * 60;
        double backupVelocity = motor2.getVelocity() / motor2.getCPR() * 60;
        realVelocity = usingPrimaryEncoder ? primaryVelocity : backupVelocity;

        if (!enabled || Math.abs(targetVelocity) < 20) {
            return;
        }

        if (disconnectTimer.milliseconds() >= currentSampleInterval) {
            disconnectTimer.reset();
            if (motor1.getCurrent(CurrentUnit.AMPS) < 1e-3) {
                shooterMotorDisconnected = true;
            } else if (motor2.getCurrent(CurrentUnit.AMPS) < 1e-3) {
                shooterMotorDisconnected = true;
            }
        }

        if (usingPrimaryEncoder && Math.abs(primaryVelocity) < 1e-3
                && Math.abs(backupVelocity) >= 1e-3) {
            usingPrimaryEncoder = false;
            realVelocity = backupVelocity;
        }
    }

    private void updateTolerance() {
        boolean currentlyInTolerance = enabled
                && Math.abs(targetVelocity - realVelocity) < velocityTolerance;

        toleranceDebouncer.periodic(currentlyInTolerance, inToleranceTime, 0);
    }

    private void setPower(double power) {
        motor1.set(power);
        motor2.set(power);
    }

    public void enable() {
        if (!enabled) {
            disconnectTimer.reset();
        }

        enabled = true;
    }

    public void disable() {
        enabled = false;
        controller.reset();
        toleranceDebouncer.periodic(false, 0, 0);
    }

    public Action enableAction() {
        return new InstantAction(this::enable);
    }

    public Action disableAction() {
        return new InstantAction(this::disable);
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public double getRealVelocity() {
        return realVelocity;
    }

    public double getFlightTime(double distanceToGoal) {
        return turret.getFlightTime(distanceToGoal);
    }

    public boolean inTolerance() {
        return toleranceDebouncer.getState();
    }

    public boolean isEnabled() {
        return enabled;
    }

    public boolean isShooterMotorDisconnected() {
        return shooterMotorDisconnected;
    }

    public boolean isUsingPrimaryEncoder() {
        return usingPrimaryEncoder;
    }

    public boolean isShooting() {
        return shooting;
    }

    public Action shootPollen(double shootTime) {
        Action action = new SequentialAction(
                new InstantAction(() -> shooting = true),
                enableAction(),
                new CustomActions.WaitUntilAction(this::inTolerance),
                new InstantAction(intake::openGate),
                new SleepAction(0.1),
                new InstantAction(intake::intakeFull),
                new SleepAction(shootTime),
                new InstantAction(intake::closeGate),
                new InstantAction(intake::intake),
                new InstantAction(() -> shooting = false)
        );

        return new CustomActions.IfElseAction(() -> !shooting && !turret.isOutOfRange(), action);
    }

    public Action shootPollen(int count) {
        return shootPollen(shootTimes[count - 1]);
    }
}
