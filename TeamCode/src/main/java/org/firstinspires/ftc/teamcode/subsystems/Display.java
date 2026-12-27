package org.firstinspires.ftc.teamcode.subsystems;

import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.teamcode.util.ColorUtils.Color;

import java.util.List;

public class Display {
    private final List<ServoEx> lights;

    private final Ramp nectarRamp;
    private final Ramp pollenRamp;

    private final Turret nectarTurret;
    private final Turret pollenTurret;

    private Color[] colorOverride = {};

    private boolean judgingMode;

    public Display(List<ServoEx> lights, Ramp nectarRamp, Ramp pollenRamp,
                   Turret nectarTurret, Turret pollenTurret) {
        this.lights = lights;
        this.nectarRamp = nectarRamp;
        this.pollenRamp = pollenRamp;
        this.nectarTurret = nectarTurret;
        this.pollenTurret = pollenTurret;
    }

    public void periodic() {
        if (colorOverride.length > 0) {
            for (int i = 0; i < lights.size(); i++) {
                lights.get(i).set(colorOverride[i % colorOverride.length].getFloodlightColor());
            }
            return;
        }

        if (!judgingMode && (pollenTurret.isOutOfRange() || nectarTurret.isOutOfRange())) {
            fill(Color.RED);
            return;
        }

        int nectarCount = nectarRamp.getCount();
        int pollenCount = pollenRamp.getCount();

        boolean fillPollenSlots = judgingMode && pollenCount > 2;

        for (int i = 0; i < lights.size(); i++) {
            Color color = Color.NONE;
            if (i < nectarCount) {
                color = Bot.alliance.getColor();
            } else if (fillPollenSlots || i - nectarCount < pollenCount) {
                color = Color.YELLOW;
            }
            lights.get(i).set(color.getFloodlightColor());
        }
    }

    public void clear() {
        fill(Color.NONE);
    }

    public void setColorOverride(Color... colors) {
        colorOverride = colors;
    }

    public void setJudgingMode(boolean judgingMode) {
        this.judgingMode = judgingMode;
    }

    private void fill(Color color) {
        for (ServoEx light : lights) {
            light.set(color.getFloodlightColor());
        }
    }
}
