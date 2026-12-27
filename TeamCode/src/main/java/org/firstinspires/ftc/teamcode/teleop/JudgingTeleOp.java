package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Trigger;

@TeleOp(name = "Judging", group = "TeleOp")
public class JudgingTeleOp extends BaseTeleOp {
    public JudgingTeleOp() {
        super(true);
    }

    @Override
    public void init() {
        super.init();
        bot.display.setJudgingMode(true);
    }

    @Override
    public void loop() {
        if (gamepad1.getButton(Button.LEFT_BUMPER)) {
            bot.pollen.intake.outtake();
            bot.nectar.intake.outtake();
        } else if (gamepad1.getTrigger(Trigger.LEFT_TRIGGER) > 0.2) {
            bot.pollen.intake.intake();
            bot.nectar.intake.intake();
        } else {
            bot.pollen.intake.stop();
            bot.nectar.intake.stop();
        }

        if (gamepad1.wasJustPressed(Button.DPAD_LEFT)) {
            bot.wxyz.toggle();
        }
    }
}
