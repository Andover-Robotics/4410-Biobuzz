package org.firstinspires.ftc.teamcode.teleop.util;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

@TeleOp(name = "Position Turret", group = "Utility")
public class PositionTurret extends OpMode {
    private static final double POSITION_STEP = 0.005;

    private GamepadEx gamepad1;

    private ServoEx[] pollenServos;
    private ServoEx[] nectarServos;

    private boolean pollenSelected = true;

    @Override
    public void init() {
        gamepad1 = new GamepadEx(super.gamepad1);

        pollenServos = new ServoEx[]{
                new ServoEx(hardwareMap, "pollenTurret1"),
                new ServoEx(hardwareMap, "pollenTurret2")
        };
        nectarServos = new ServoEx[]{
                new ServoEx(hardwareMap, "nectarTurret1"),
                new ServoEx(hardwareMap, "nectarTurret2")
        };
    }

    @Override
    public void init_loop() {
        if (gamepad1.wasJustPressed(Button.DPAD_LEFT)) {
            pollenSelected = true;
        } else if (gamepad1.wasJustPressed(Button.DPAD_RIGHT)) {
            pollenSelected = false;
        }

        telemetry.addData("Selected turret", pollenSelected ? "Pollen" : "Nectar");
        telemetry.addLine("D-pad left/right: Pollen/Nectar");
    }

    @Override
    public void loop() {
        gamepad1.readButtons();

        ServoEx[] selectedServos = pollenSelected ? pollenServos : nectarServos;

        double position = selectedServos[0].getRawPosition();

        double adjustment = 0;

        if (gamepad1.wasJustPressed(Button.DPAD_DOWN)) {
            adjustment = -POSITION_STEP;
        } else if (gamepad1.wasJustPressed(Button.DPAD_UP)) {
            adjustment = POSITION_STEP;
        }

        if (adjustment != 0) {
            position = Range.clip(position + adjustment, 0, 1);
            for (ServoEx servo : selectedServos) {
                servo.set(position);
            }
        }

        telemetry.addData("Selected turret", pollenSelected ? "Pollen" : "Nectar");
        telemetry.addData("Servo position", "%.3f", position);
        telemetry.addLine("D-pad up/down: adjust servo position");
        telemetry.update();
    }
}
