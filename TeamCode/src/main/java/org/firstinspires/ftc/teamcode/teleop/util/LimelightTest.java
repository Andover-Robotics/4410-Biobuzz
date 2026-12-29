package org.firstinspires.ftc.teamcode.teleop.util;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.auto.config.Drawing;
import org.firstinspires.ftc.teamcode.auto.config.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.subsystems.BotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;

import java.util.List;

@TeleOp(name = "Limelight Test", group = "Utility")
public class LimelightTest extends OpMode {
    private PinpointLocalizer localizer;
    private Limelight limelight;
    private FtcDashboard dashboard;

    @Override
    public void init() {
        dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        localizer = new PinpointLocalizer(hardwareMap);
        limelight = new Limelight(hardwareMap.get(Limelight3A.class, "limelight"), localizer, telemetry);
        limelight.start();
    }

    @Override
    public void start() {
        BotOpMode.resetToCorner(localizer, true, BotOpMode.Side.LEFT);
    }

    @Override
    public void loop() {
        localizer.update();

        Pose2d pose = localizer.getPose();
        telemetry.addData("Pose", "%.2f %.2f %.2f", pose.position.x, pose.position.y, Math.toDegrees(pose.heading.log()));

        updateField();
    }

    private void updateField() {
        List<Limelight.Detection> detections = limelight.getDetections();

        TelemetryPacket packet = new TelemetryPacket();
        Canvas field = packet.fieldOverlay();
        field.setStroke("#FF0000");
        Drawing.drawRobot(field, localizer.getPose());
        for (Limelight.Detection ball : detections) {
            drawBall(field, ball);
        }
        dashboard.sendTelemetryPacket(packet);

        limelight.updateTelemetry();

        telemetry.update();
    }

    private static void drawBall(Canvas field, Limelight.Detection ball) {
        switch (ball.type) {
            case POLLEN:
                field.setFill("#FFD700");
                break;
            case NECTAR:
                field.setFill("#EF3038");
                break;
            default:
                field.setFill("#D946EF");
                break;
        }

        field.fillCircle(ball.fieldPosition.x, ball.fieldPosition.y, ball.type.radius * 2);
    }

    @Override
    public void stop() {
        limelight.stop();
    }
}
