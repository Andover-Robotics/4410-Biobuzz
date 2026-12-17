package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.BooleanDebouncer;

import java.util.Optional;

@Config
public class RampSensors {
    public static double blockedDebounceMs = 20;
    public static double clearDebounceMs = 50;

    public static class BreakBeam {
        private final DigitalChannel channel;
        private final BooleanDebouncer debouncer = new BooleanDebouncer();

        public Optional<Boolean> overriddenState = Optional.empty();

        private BreakBeam(DigitalChannel channel) {
            this.channel = channel;
            channel.setMode(DigitalChannel.Mode.INPUT);
        }

        private void periodic() {
            overriddenState = Optional.empty();
            debouncer.periodic(!channel.getState(), blockedDebounceMs, clearDebounceMs);
        }

        private boolean hasPollen() {
            return overriddenState.orElseGet(debouncer::getState);
        }

        public void overrideState(boolean newState) {
            overriddenState = Optional.of(newState);
        }
    }

    private final Telemetry telemetry;
    private final BreakBeam[] breakBeams;

    public RampSensors(Telemetry telemetry, DigitalChannel channel1, DigitalChannel channel2,
                       DigitalChannel channel3, DigitalChannel channel4) {
        this.telemetry = telemetry;
        breakBeams = new BreakBeam[] {
                new BreakBeam(channel1),
                new BreakBeam(channel2),
                new BreakBeam(channel3),
                new BreakBeam(channel4)
        };
    }


    public void periodic() {
        for (BreakBeam breakBeam : breakBeams) {
            breakBeam.periodic();
        }

        if (getPollenCount() == 3 && !(hasPollen(0) && hasPollen(1))) {
            for (BreakBeam breakBeam : breakBeams) {
                breakBeam.overrideState(true);
            }
        }
    }

    public boolean hasPollen(int position) {
        return breakBeams[position].hasPollen();
    }

    public int getPollenCount() {
        int count = 0;
        for (BreakBeam breakBeam : breakBeams) {
            if (breakBeam.hasPollen()) {
                count++;
            }
        }

        return count;
    }

    public int getLength() {
        return breakBeams.length;
    }

    public void updateTelemetry() {
        for (int i = 0; i < breakBeams.length; i++) {
            telemetry.addData("Ramp/Pollen position " + i, hasPollen(i));
        }
    }
}
