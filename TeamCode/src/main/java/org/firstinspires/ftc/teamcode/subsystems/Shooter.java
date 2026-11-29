package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.util.InterpLUT;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.util.BooleanDebouncer;

@Config
public class Shooter {
    public static double kP = 0.025;
    public static double kI = 0;
    public static double kD = 0;
    public static double kF = 0.00255;
    public static double windupRange = 0;
    public static boolean voltageCompensation = true;

    public static double velocityTolerance = 100;
    public static double inToleranceTimeMs = 250;

    public static boolean manual = false;
    public static double manualVelocity = 0;

    public static double[] shootTimes = {60, 135, 200, 600};

    public static double minDistance = 37;
    public static double maxDistance = 52;

    public static double sotmGain = 2.5;
    public static int interpolationOffset = -20;

    private static final InterpLUT VELOCITY_LOOKUP_TABLE = new InterpLUT()
            .add(minDistance, 3025)
            .add(40, 3050)
            .add(43, 3075)
            .add(46, 3100)
            .add(49, 3125)
            .add(maxDistance, 3180) //3250
            .createLUT();

    private static final InterpLUT FLIGHT_TIME_LOOKUP_TABLE = new InterpLUT()
            .add(minDistance, 0.75)
            .add(maxDistance, 0.75)
            .createLUT();

    private final Telemetry telemetry;
    private final MotorEx motor1;
    private final MotorEx motor2;
    private final VoltageSensor voltageSensor;
    private final PIDFController controller;
    private final Intake intake;
    private final Turret turret;
    private final BooleanDebouncer toleranceDebouncer = new BooleanDebouncer();

    private boolean enabled;
    private boolean usingPrimaryEncoder = true;
    private boolean shooterMotorDisconnected;

    private double targetVelocity;
    private double realVelocity;
    private double currentDrawOne;
    private double currentDrawTwo;

    private boolean shooting;

    public Shooter(Telemetry telemetry, MotorEx motor1, MotorEx motor2,
                   VoltageSensor voltageSensor,
                   Intake intake, Turret turret) {
        this.telemetry = telemetry;
        this.motor1 = motor1;
        this.motor2 = motor2;
        this.voltageSensor = voltageSensor;
        this.intake = intake;
        this.turret = turret;

        this.motor1.setRunMode(Motor.RunMode.RawPower);
        this.motor2.setRunMode(Motor.RunMode.RawPower);
        this.motor2.setInverted(true);

        controller = new PIDFController(kP, kI, kD, kF);
        controller.integrationControl.setIntegrationBounds(-windupRange, windupRange);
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
        double outputVolts = controller.calculate(realVelocity, targetVelocity);

        if (voltageCompensation) {
            setPower(outputVolts / voltageSensor.getVoltage());
        } else {
            setPower(outputVolts);
        }
    }

    public void updateTelemetry() {
        telemetry.addData("Shooter/Enabled", enabled);
        telemetry.addData("Shooter/Target velocity", targetVelocity);
        telemetry.addData("Shooter/Actual velocity", realVelocity);
        telemetry.addData("Shooter/In tolerance", inTolerance());
        telemetry.addData("Shooter/Encoder", usingPrimaryEncoder ? "PRIMARY" : "BACKUP");
        telemetry.addData("Shooter/Motor disconnect detected", shooterMotorDisconnected);
    }

    private double requestedVelocity() {
        if (manual) {
            return manualVelocity;
        }

        return interpolationOffset + VELOCITY_LOOKUP_TABLE.get(turret.getDistanceToGoal())
                + sotmGain * turret.getDistanceToGoalRate();
    }

    private void updateMotorData() {
        double primaryVelocity = motor1.getVelocity() / motor1.getCPR() * 60;
        double backupVelocity = motor2.getVelocity() / motor2.getCPR() * 60;
        realVelocity = usingPrimaryEncoder ? primaryVelocity : backupVelocity;

        currentDrawOne = motor1.getCurrent(CurrentUnit.AMPS);
        currentDrawTwo = motor2.getCurrent(CurrentUnit.AMPS);

        if (!enabled || Math.abs(targetVelocity) < 1e-3) {
            return;
        }

        if ((currentDrawOne < 1e-3) != (currentDrawTwo < 1e-3)) {
            shooterMotorDisconnected = true;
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

        toleranceDebouncer.periodic(currentlyInTolerance, inToleranceTimeMs, 0);
    }

    private void setPower(double power) {
        motor1.set(power);
        motor2.set(power);
    }

    public void enable() {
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

    private double getCurrentDrawOne() {
        return currentDrawOne;
    }

    private double getCurrentDrawTwo() {
        return currentDrawTwo;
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

    public Action shootPollen(double shootTimeMs) {
        Action sequence = new SequentialAction(
                enableAction(),
                packet -> !inTolerance(),
                new InstantAction(intake::openGate),
                new SleepAction(0.1),
                new InstantAction(intake::intakeFull),
                new SleepAction(shootTimeMs / 1000.0),
                new InstantAction(intake::closeGate),
                new InstantAction(intake::store));

        return new Action() {
            private boolean started;

            @Override
            public boolean run(TelemetryPacket packet) {
                if (!started) {
                    if (shooting || turret.isOutOfRange()) return false;
                    started = true;
                    shooting = true;
                }
                shooting = sequence.run(packet);
                return shooting;
            }
        };
    }

    public Action shootPollen(int count) {
        return shootPollen(shootTimes[count - 1]);
    }

    public static double getFlightTime(double distanceToGoal) {
        return FLIGHT_TIME_LOOKUP_TABLE.get(distanceToGoal);
    }
}
