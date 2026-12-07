package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.subsystems.BotOpMode;
@TeleOp(name = "Judging")
public class JudgingTeleOp extends BotOpMode {
    private GamepadEx gp1;

    public static boolean isRunning = false;

    @Override
    public void init(){
        gp1 = new GamepadEx(super.gamepad1);
        super.init();
        bot.intake.upWxyz();
        bot.intake.closeGate();
        isRunning = true;
        resetToCorner(true, Side.LEFT);
    }

    public void loop(){
        super.loop();
        gp1.readButtons();

        if (gp1.getButton(GamepadKeys.Button.LEFT_BUMPER)) {
            bot.intake.outtake();
        } else if (gp1.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.2) {
            bot.intake.intake();
        } else {
            bot.intake.stop();
        }

        if (gp1.wasJustPressed(GamepadKeys.Button.DPAD_DOWN)) {
            bot.intake.toggleGate();
        }

        if (gp1.wasJustPressed(GamepadKeys.Button.DPAD_LEFT)) {
            bot.intake.toggleWxyz();
        }
    }

    @Override
    public void stop() {
        isRunning = false;
    }
}
