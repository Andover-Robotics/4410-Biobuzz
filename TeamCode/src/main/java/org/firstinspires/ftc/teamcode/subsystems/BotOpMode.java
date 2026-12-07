package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.teleop.BaseTeleOp;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;

public class BotOpMode extends OpMode {
    protected Bot bot;
    private final List<Action> actions = new ArrayList<>();

    public enum Side {
        NONE,
        LEFT,
        RIGHT
    }

    public void resetToCorner(boolean heading, BaseTeleOp.Side side) {
        if (side == BaseTeleOp.Side.NONE) {
            return;
        }

        double cornerX = 141.5 / 2 - (13.780 / 2 + 2.559);
        Pose2d corner = new Pose2d(side == BaseTeleOp.Side.RIGHT ? cornerX : -cornerX, 13.710 / 2 - 141.5 / 2,
                side == BaseTeleOp.Side.RIGHT ? 0 : Math.PI);
        bot.drive.localizer.setPose(heading ? corner : new Pose2d(corner.position, bot.drive.localizer.getPose().heading));
        bot.drive.localizer.update();
    }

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
    public void start() {
        bot.init();
    }

    @Override
    public void loop() {
        TelemetryPacket packet = actions.isEmpty() ? null : new TelemetryPacket();
        bot.periodic();
        if (packet == null) return;
        for (Iterator<Action> iterator = actions.iterator(); iterator.hasNext();) {
            if (!iterator.next().run(packet)) iterator.remove();
        }
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    @Override
    public void stop() {
        actions.clear();
        bot.stop();
    }
}
