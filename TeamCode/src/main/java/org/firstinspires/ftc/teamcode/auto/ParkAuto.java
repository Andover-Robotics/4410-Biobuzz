package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Poses.leftStartingPose;
import static org.firstinspires.ftc.teamcode.auto.Poses.rightStartingPose;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.BotOpMode;

@Autonomous(name = "Park Auto", group = "Auto")
public class ParkAuto extends BotOpMode {
    private Action auto;

    public enum StartingSide {
        LEFT,
        RIGHT,
        NONE
    }

    public static class AutoConfig {
        public StartingSide startingSide = StartingSide.LEFT;
        public static double distance = 0;
    }

    private final AutoConfig config = new AutoConfig();

    @Override
    public void init() {
        super.init();
    }

    @Override
    public void init_loop() {
        super.init_loop();

        telemetry.addData("Park Auto/Starting Pose", bot.drive.localizer.getPose());
        telemetry.addData("Park Auto/Starting Side", config.startingSide);
        telemetry.addData("Park Auto/Distance", config.distance);
        telemetry.addLine("Press X to toggle starting side");
        telemetry.addLine("Press Y to turn off starting side");
        telemetry.addLine("Press Left/Right to increment/decrement distance");

        if (gamepad1.xWasPressed()) {
            config.startingSide = config.startingSide == StartingSide.LEFT
                    ? StartingSide.RIGHT : StartingSide.LEFT;
        }

        if (gamepad1.yWasPressed()) {
            config.startingSide = StartingSide.NONE;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            config.distance -= 1;
        }

        if (gamepad1.dpadRightWasPressed()) {
            config.distance += 1;
        }
    }

    @Override
    public void start() {
        super.start();

        Pose2d start;

        switch (config.startingSide) {
            case LEFT:
                start = leftStartingPose;
                break;
            case RIGHT:
                start = rightStartingPose;
                break;
            default:
                start = bot.drive.localizer.getPose();
                break;
        }

        bot.drive.localizer.setPose(start);

        auto = bot.drive.actionBuilder(start)
                .strafeTo(new Vector2d(start.position.x + config.distance, start.position.y + 2))
                .build();

        schedule(auto);
    }
}
