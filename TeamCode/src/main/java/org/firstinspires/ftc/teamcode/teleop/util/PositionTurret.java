package org.firstinspires.ftc.teamcode.teleop.util;

import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.teamcode.subsystems.Turret;

@TeleOp(name = "Position Turret", group = "Utility")
public class PositionTurret extends OpMode {
    private static final PoseVelocity2d STATIONARY = new PoseVelocity2d(new Vector2d(0, 0), 0);
    private GamepadEx gamepad1;
    private Turret turret;

    private boolean previousManual;
    private double previousManualPositionDegrees;
    private double[] previousAngles;
    private double[] previousServoPositions;

    @Override
    public void init() {
        gamepad1 = new GamepadEx(super.gamepad1);
        previousManual = Turret.manual;
        previousManualPositionDegrees = Turret.manualPositionDegrees;
        previousAngles = Turret.angles;
        previousServoPositions = Turret.servoPositions;
        Turret.manual = true;
        Turret.manualPositionDegrees = 0;
        Turret.angles = new double[] {0, 1};
        Turret.servoPositions = new double[] {0, 1};
        turret = new Turret(
                telemetry,
                null,
                new ServoEx(hardwareMap, "turret1"),
                new ServoEx(hardwareMap, "turret2"));
    }

    @Override
    public void loop() {
        gamepad1.readButtons();
        if (gamepad1.wasJustPressed(Button.DPAD_DOWN)) {
            Turret.manualPositionDegrees -= 0.005;
        } else if (gamepad1.wasJustPressed(Button.DPAD_UP)) {
            Turret.manualPositionDegrees += 0.005;
        }
        Turret.manualPositionDegrees = Math.max(0, Math.min(Turret.manualPositionDegrees, 1));
        turret.periodic(STATIONARY);

        telemetry.addData("Position Turret/Position", Turret.manualPositionDegrees);
        turret.updateTelemetry();

        telemetry.update();
    }

    @Override
    public void stop() {
        Turret.manual = previousManual;
        Turret.manualPositionDegrees = previousManualPositionDegrees;
        Turret.angles = previousAngles;
        Turret.servoPositions = previousServoPositions;
    }
}
