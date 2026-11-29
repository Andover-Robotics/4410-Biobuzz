package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;

public class BotOpMode extends OpMode {
    protected Bot bot;
    private final List<Action> actions = new ArrayList<>();

    @Override
    public void init() {
        actions.clear();
        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry());

        bot = new Bot(hardwareMap, telemetry);
    }

    protected void schedule(Action action) {
        actions.add(action);
    }

    @Override
    public void loop() {
        TelemetryPacket packet = actions.isEmpty() ? null : new TelemetryPacket();
        bot.periodic(packet);
        if (packet == null) return;
        for (Iterator<Action> iterator = actions.iterator(); iterator.hasNext();) {
            if (!iterator.next().run(packet)) iterator.remove();
        }
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    @Override
    public void stop() {
        actions.clear();
        bot.drive.stop();
        bot.shooter.disable();
        bot.shooter.periodic();
        bot.intake.closeGate();
        bot.intake.stop();
        bot.intake.periodic();
        bot.closeWebcam();
    }
}
