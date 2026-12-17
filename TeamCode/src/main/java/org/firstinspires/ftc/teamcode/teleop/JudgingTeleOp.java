package org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.subsystems.BotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@TeleOp(name = "Judging", group = "TeleOp")
public class JudgingTeleOp extends BotOpMode {
    private GamepadEx gp1;

    @Override
    public void init() {
        super.init();
        gp1 = new GamepadEx(super.gamepad1);

        bot.display.setJudgingMode(true);
    }

    @Override
    public void start() {
        super.start();

        bot.drive.localizer.setPose(new Pose2d(Turret.rightTarget.x+20, Turret.rightTarget.y - 20, Math.toRadians(180)));
    }

    @Override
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
}
