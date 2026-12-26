package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.variable.CustomVariable;

import org.firstinspires.ftc.teamcode.auto.config.PinpointLocalizer;

public class ShootingGroup {
    public final String name;
    public final Intake intake;
    public final Shooter shooter;
    public final Turret turret;
    public final RampSensors rampSensors;
    private final PinpointLocalizer localizer;

    public ShootingGroup(String name, Intake intake, Shooter shooter, Turret turret, RampSensors rampSensors,
                         PinpointLocalizer localizer) {
        this.name = name;
        this.intake = intake;
        this.shooter = shooter;
        this.turret = turret;
        this.rampSensors = rampSensors;
        this.localizer = localizer;
    }

    public CustomVariable dashboardConfig(DashboardConfig dashboard) {
        CustomVariable config = new CustomVariable();
        config.putVariable("Intake", dashboard.from(intake));
        config.putVariable("Shooter", dashboard.from(shooter));
        config.putVariable("Turret", dashboard.from(turret));
        config.putVariable("RampSensors", dashboard.from(rampSensors));
        return config;
    }

    public void periodic() {
        turret.periodic(localizer.getVelocity());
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
