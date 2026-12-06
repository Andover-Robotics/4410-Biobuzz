package org.firstinspires.ftc.teamcode.teleop.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.subsystems.sensors.Webcam;
import org.firstinspires.ftc.teamcode.subsystems.sensors.Webcam.Alliance;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

@TeleOp(name = "Webcam Test", group = "Test")
public class WebcamTest extends OpMode {
    private GamepadEx gamepad1;
    private Webcam webcam;
    private VisionPortal visionPortal;
    private Alliance alliance = Alliance.RED;

    @Override
    public void init() {
        gamepad1 = new GamepadEx(super.gamepad1);
        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry());

        // An empty library exposes each hive tag's image center as a single detection.
        AprilTagProcessor aprilTagProcessor = new AprilTagProcessor.Builder()
                .setTagLibrary(new AprilTagLibrary.Builder().build())
                .build();
        visionPortal = VisionPortal.easyCreateWithDefaults(
                hardwareMap.get(WebcamName.class, "Webcam 1"), aprilTagProcessor);

        webcam = new Webcam(telemetry, aprilTagProcessor, alliance);
    }

    @Override
    public void loop() {
        gamepad1.readButtons();

        if (gamepad1.wasJustPressed(Button.Y)) {
            alliance = alliance == Alliance.RED ? Alliance.BLUE : Alliance.RED;
            webcam.setAlliance(alliance);
        }

        if (gamepad1.wasJustPressed(Button.A)) {
            webcam.reset();
        }

        webcam.periodic();

        webcam.updateTelemetry();
        telemetry.addData("Webcam test/Camera state", visionPortal.getCameraState());
        telemetry.addData("Webcam test/Reset", "A");
        telemetry.addData("Webcam test/Switch alliance", "Y");
        telemetry.update();
    }

    @Override
    public void stop() {
        visionPortal.close();
    }
}
