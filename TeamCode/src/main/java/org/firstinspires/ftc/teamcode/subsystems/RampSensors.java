package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.BooleanDebouncer;

import java.util.Optional;

public class RampSensors {
    public static class BreakBeam {
        private final DigitalChannel channel;
        private final BooleanDebouncer debouncer = new BooleanDebouncer();

        public Optional<Boolean> overriddenState = Optional.empty();

        private BreakBeam(DigitalChannel channel) {
            this.channel = channel;
            channel.setMode(DigitalChannel.Mode.INPUT);
        }

        private void periodic(double blockedDebounceTime, double clearDebounceTime) {
            overriddenState = Optional.empty();
            debouncer.periodic(!channel.getState(), blockedDebounceTime, clearDebounceTime);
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
    private final double blockedDebounceTime;
    private final double clearDebounceTime;

    public RampSensors(
            Telemetry telemetry,
            String telemetryPrefix,
            double blockedDebounceTime,
            double clearDebounceTime,
            DigitalChannel... channels
    ) {
        this.telemetry = telemetry;
        this.telemetryPrefix = telemetryPrefix;
        this.blockedDebounceTime = blockedDebounceTime;
        this.clearDebounceTime = clearDebounceTime;
        breakBeams = new BreakBeam[channels.length];
        for (int i = 0; i < channels.length; i++) {
            breakBeams[i] = new BreakBeam(channels[i]);
        }
    }

    public void periodic() {
        for (BreakBeam breakBeam : breakBeams) {
            breakBeam.periodic(blockedDebounceTime, clearDebounceTime);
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
        if (!telemetryPrefix.isEmpty()) {
            telemetry.addData(telemetryPrefix + "/Ramp count", getPollenCount());
        }
        String prefix = telemetryPrefix.isEmpty() ? "Ramp/Pollen position " : telemetryPrefix + "/Ramp sensor ";
        for (int i = 0; i < breakBeams.length; i++) {
            telemetry.addData(prefix + i, hasPollen(i));
        }
    }
}
