package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.util.ColorUtils;

@TeleOp(name = "Main TeleOp", group = "TeleOp")
public class MainTeleOp extends BaseTeleOp {
    public MainTeleOp() {
        super(false);
    }

    @Override
    public void start() {
        resetRuntime();
        super.start();
    }

    @Override
    public void loop() {
        double elapsed = getRuntime();

        if (elapsed >= 135 && elapsed < 150) {
            double phase = elapsed >= 145 ? (elapsed - 145) * 4 : elapsed - 135;
            if (phase % 1 < 0.5) {
                bot.display.setColorOverride(ColorUtils.Color.RED, ColorUtils.Color.YELLOW,
                        ColorUtils.Color.GREEN, ColorUtils.Color.BLUE);
            } else {
                bot.display.setColorOverride(ColorUtils.Color.NONE);
            }
        } else {
            bot.display.setColorOverride();
        }

        super.loop();
    }

    @Override
    public void stop() {
        super.stop();
        bot.display.setColorOverride();
        bot.display.periodic();
    }
}
