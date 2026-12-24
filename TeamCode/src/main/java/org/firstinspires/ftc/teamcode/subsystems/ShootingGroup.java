package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.auto.config.PinpointLocalizer;

public class ShootingGroup {
    public final Intake intake;
    public final Shooter shooter;
    public final Turret turret;
    public final RampSensors rampSensors;
    private final PinpointLocalizer localizer;

    public ShootingGroup(Intake intake, Shooter shooter, Turret turret, RampSensors rampSensors,
                         PinpointLocalizer localizer) {
        this.intake = intake;
        this.shooter = shooter;
        this.turret = turret;
        this.rampSensors = rampSensors;
        this.localizer = localizer;
    }

    public void periodic() {
        turret.periodic(localizer.getVelocity());
        rampSensors.periodic();
        intake.periodic();
        shooter.periodic();
    }

    public void updateTelemetry() {
        intake.updateTelemetry();
        rampSensors.updateTelemetry();
        turret.updateTelemetry();
        shooter.updateTelemetry();
    }
}
