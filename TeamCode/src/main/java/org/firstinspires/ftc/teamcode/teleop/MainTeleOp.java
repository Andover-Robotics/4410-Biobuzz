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

        // TODO lights

        super.loop();
    }

    @Override
    public void stop() {
        super.stop();
    }
}
