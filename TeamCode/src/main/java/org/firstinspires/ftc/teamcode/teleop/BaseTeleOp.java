package org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;

import org.firstinspires.ftc.teamcode.subsystems.BotOpMode;

@Config
public class BaseTeleOp extends BotOpMode {
    private final boolean isSolo;
    protected GamepadEx gamepad1;
    protected GamepadEx gamepad2;

    public BaseTeleOp(boolean solo) {
        super();

        this.isSolo = solo;
    }

    @Override
    public void init() {
        super.init();
        gamepad1 = new GamepadEx(super.gamepad1);
        gamepad2 = new GamepadEx(super.gamepad2);
    }

    @Override
    public void init_loop() {
        super.init_loop();
        gamepad1.readButtons();
        gamepad2.readButtons();
    }

    @Override
    public void start() {
        super.start();
    }

    @Override
    public void loop() {
        gamepad1.readButtons();
        gamepad2.readButtons();

        super.loop();
    }
}
