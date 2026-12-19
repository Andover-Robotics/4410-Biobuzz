package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.ColorUtils;

import java.util.List;

@Config
public class Display {
    private final Telemetry telemetry;
    private final List<ServoEx> lights;
    private final Turret turret;
    private final RampSensors rampSensors;

    private ColorUtils.Color solidColor = ColorUtils.Color.NONE;

    private boolean judgingMode;
    private int hasPollenCount = 0;
    private ColorUtils.Color[] colorOverride = {};

    public Display(Telemetry telemetry, List<ServoEx> lights,
                   Turret turret, RampSensors rampSensors) {
        this.telemetry = telemetry;
        this.lights = lights;
        this.turret = turret;
        this.rampSensors = rampSensors;
    }

    public void periodic() {
        if (colorOverride.length > 0) {
            for (int i = 0; i < lights.size(); i++) {
                ColorUtils.Color color = colorOverride[i % colorOverride.length];
                lights.get(i).set(color.getFloodlightColor());
            }
            return;
        }

        if (solidColor != ColorUtils.Color.NONE) {
            for (ServoEx light : lights) {
                light.set(solidColor.getFloodlightColor());
            }
            return;
        }

        for (int i = 0; i < rampSensors.getLength(); i++) {
            ColorUtils.Color color = ColorUtils.Color.NONE;

            if (judgingMode) {
                if (rampSensors.getPollenCount() > 2 || rampSensors.hasPollen(i)) {
                    color = ColorUtils.Color.YELLOW;
                }
            } else {
                if (rampSensors.hasPollen(i)) {
                    color = turret.isOutOfRange() ? ColorUtils.Color.RED : ColorUtils.Color.YELLOW;
                }
            }

            lights.get(i).set(color.getFloodlightColor());
        }
    }

    public void updateTelemetry() {}

    public void setColorOverride(ColorUtils.Color... colors) {
        colorOverride = colors;
    }

    public void setSolidColor(ColorUtils.Color solidColor) {
        this.solidColor = solidColor;
    }

    public void setJudgingMode(boolean judgingMode) {
        this.judgingMode = judgingMode;
    }
}
