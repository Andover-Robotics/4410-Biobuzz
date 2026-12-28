package org.firstinspires.ftc.teamcode.teleop.util;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.subsystems.Bot;
import org.firstinspires.ftc.teamcode.subsystems.Webcam;

@TeleOp(name = "Webcam Test", group = "Utility")
public class WebcamTest extends OpMode {
    private static final int STREAM_FPS = 15;

    private FtcDashboard dashboard;
    private Webcam webcam;

    @Override
    public void init() {
        dashboard = FtcDashboard.getInstance();

        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        webcam = new Webcam(hardwareMap.get(WebcamName.class, "Webcam 1"));

        dashboard.startCameraStream(webcam.getStreamSource(), STREAM_FPS);
    }

    @Override
    public void init_loop() {
        webcam.periodic();
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_left) {
            Bot.ALLIANCE = Bot.Alliance.RED;
        } else if (gamepad1.dpad_right) {
            Bot.ALLIANCE = Bot.Alliance.BLUE;
        }

        webcam.periodic();

        telemetry.addData("Alliance", Bot.ALLIANCE);
        telemetry.addLine("D-pad left/right: red/blue");

        if (!webcam.hasTarget()) {
            telemetry.addLine("No april tags visible");
        } else {
            telemetry.addData("Hive", webcam.getHiveName());
            telemetry.addData("tx", "%.2f", webcam.getTx());
            telemetry.addData("ty", "%.2f", webcam.getTy());
            telemetry.addData("Range", "%.2f", webcam.getRange());

            double height = webcam.getHeight();
            telemetry.addData("Height", "%.2f", height);
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        dashboard.stopCameraStream();
        webcam.close();
    }
}
