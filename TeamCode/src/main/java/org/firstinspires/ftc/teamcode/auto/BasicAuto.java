package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;

import org.firstinspires.ftc.teamcode.subsystems.Bot;

@Config
@Autonomous(name = "Basic Auto")
public class BasicAuto extends LinearOpMode {
    // Example field poses in inches and radians. Replace with the measured match poses.
    public static Pose2d startPose = new Pose2d(0, 0, 0);
    public static Pose2d parkPose = new Pose2d(5, 0, 0);

    private Bot bot;
    private Action builtAuto;

    private void buildAuto() {
        bot.drive.localizer.setPose(startPose);
        TrajectoryActionBuilder builder = bot.drive.actionBuilder(startPose)
                .strafeToSplineHeading(parkPose.position, parkPose.heading);
        builtAuto = builder.build();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        bot = new Bot(hardwareMap, telemetry);
        GamepadEx driver = new GamepadEx(gamepad1);

        try {
            while (opModeInInit()) {
                driver.readButtons();

                if (driver.wasJustPressed(Button.RIGHT_BUMPER)) {
                    buildAuto();
                }

                telemetry.addData("Route", builtAuto == null ? "Builds at START" : "Built");
                telemetry.addLine("Press right bumper to build");
                telemetry.update();
            }

            waitForStart();
            if (isStopRequested()) return;
            if (builtAuto == null) buildAuto();

            Actions.runBlocking(new RaceAction(bot.actionPeriodic(), builtAuto));
        } finally {
            bot.stop();
        }
    }
}
