package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.BooleanDebouncer;

import java.util.Optional;

@Config
public class Ramp {
    public static volatile double BLOCKED_DEBOUNCE_TIME = 20;
    public static volatile double CLEAR_DEBOUNCE_TIME = 50;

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
            debouncer.periodic(!channel.getState(), BLOCKED_DEBOUNCE_TIME, CLEAR_DEBOUNCE_TIME);
        }

        private boolean hasPollen() {
            return overriddenState.orElseGet(debouncer::getState);
        }

        public void overrideState(boolean newState) {
            overriddenState = Optional.of(newState);
        }
    }

    private final Telemetry telemetry;
    private final String telemetryPrefix;
    private final BreakBeam[] breakBeams;

    public Ramp(
            String telemetryPrefix,
            Telemetry telemetry,
            DigitalChannel... channels
    ) {
        this.telemetryPrefix = telemetryPrefix;
        this.telemetry = telemetry;
        breakBeams = new BreakBeam[channels.length];
        for (int i = 0; i < channels.length; i++) {
            breakBeams[i] = new BreakBeam(channels[i]);
        }
    }

    public void periodic() {
        for (BreakBeam breakBeam : breakBeams) {
            breakBeam.periodic();
        }
    }

    public boolean hasBall(int position) {
        return breakBeams[position].hasPollen();
    }

    public int getCount() {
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
        if (!telemetryPrefix.isEmpty()) {
            telemetry.addData(telemetryPrefix + "/Ramp count", getCount());
        }
        String prefix = telemetryPrefix.isEmpty() ? "Ramp/Pollen position " : telemetryPrefix + "/Ramp sensor ";
        for (int i = 0; i < breakBeams.length; i++) {
            telemetry.addData(prefix + i, hasBall(i));
        }
    }
}
