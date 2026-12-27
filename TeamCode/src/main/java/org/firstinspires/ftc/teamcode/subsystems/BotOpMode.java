package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.variable.CustomVariable;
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
    private static final String DASHBOARD_CATEGORY = "Bot";

    public Bot bot;
    private final List<Action> actions = new ArrayList<>();
    private DashboardConfig dashboardConfig;
    private CustomVariable liveDashboardConfig;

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
        bot.drive.localizer.setPose(
                heading ? corner : new Pose2d(corner.position, bot.drive.localizer.getPose().heading));
        bot.drive.localizer.update();
    }

    @Override
    public void init() {
        actions.clear();
        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());

        bot = new Bot(hardwareMap, telemetry);
        dashboardConfig = new DashboardConfig();
        liveDashboardConfig = bot.dashboardConfig(dashboardConfig);
        dashboard.withConfigRoot(root -> {
            DashboardConfig.restoreValues(root.getVariable(DASHBOARD_CATEGORY), liveDashboardConfig);
            root.putVariable(DASHBOARD_CATEGORY, liveDashboardConfig);
        });
        dashboardConfig.applyPendingEdits();
    }

    public void schedule(Action action) {
        actions.add(action);
    }

    @Override
    public void init_loop() {
        dashboardConfig.applyPendingEdits();
    }

    @Override
    public void start() {
        dashboardConfig.applyPendingEdits();
        bot.init();
    }

    @Override
    public void loop() {
        dashboardConfig.applyPendingEdits();
        TelemetryPacket packet = actions.isEmpty() ? null : new TelemetryPacket();
        bot.periodic();
        if (packet == null) return;
        for (Iterator<Action> iterator = actions.iterator(); iterator.hasNext(); ) {
            if (!iterator.next().run(packet)) iterator.remove();
        }
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    @Override
    public void stop() {
        actions.clear();
        if (bot != null) {
            try {
                bot.stop();
            } finally {
                saveDashboardValues();
            }
        }
    }

    private void saveDashboardValues() {
        if (liveDashboardConfig == null) {
            return;
        }
        FtcDashboard.getInstance().withConfigRoot(root -> {
            if (root.getVariable(DASHBOARD_CATEGORY) == liveDashboardConfig) {
                root.putVariable(DASHBOARD_CATEGORY, DashboardConfig.copyValues(liveDashboardConfig));
            }
        });
        liveDashboardConfig = null;
    }
}
