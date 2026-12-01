package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Pose.*;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;

import org.firstinspires.ftc.teamcode.subsystems.Bot;

@Autonomous(name = "Solo Auto", group = "Auto")
public class SoloAuto extends LinearOpMode {
    private Bot bot;
    private Action builtAuto;

    private void buildAuto() {
        bot.drive.localizer.setPose(startPose);

        TrajectoryActionBuilder builder = bot.drive.actionBuilder(startPose)
                .stopAndAdd(
                        new SequentialAction(
                            new InstantAction(bot.shooter::enable),
                            new InstantAction(bot.intake::intake)
                        )
                )
                .strafeTo(new Vector2d(startPose.position.x - 5, startPose.position.y))
                .stopAndAdd(bot.shooter.shootPollen(4))
                .setTangent(Math.toRadians(180))
                .splineToSplineHeading(gardenPose, Math.toRadians(0))
                .strafeToConstantHeading(new Vector2d(gardenPose.position.x - 2, gardenPose.position.y))
                .strafeToConstantHeading(new Vector2d(gardenPose.position.x, gardenPose.position.y))
                .stopAndAdd(new SleepAction(0.5))
                .splineToConstantHeading(new Vector2d(48, -40), Math.toRadians(180))
                .splineToConstantHeading(new Vector2d(-24, -40), Math.toRadians(180))
                .splineToConstantHeading(shootPose1.position, Math.toRadians(90))
                .stopAndAdd(new InstantAction(bot.intake::downWxyz))
                .turnTo(leftFlower.heading)
                .stopAndAdd(bot.shooter.shootPollen(4))
                .strafeToSplineHeading(leftFlower.position, leftFlower.heading)
                .strafeToSplineHeading(new Vector2d(leftFlower.position.x + 1.25, leftFlower.position.y), leftFlower.heading)
                .strafeToSplineHeading(leftFlower.position, leftFlower.heading)
                .strafeToSplineHeading(new Vector2d(leftFlower.position.x + 1.25, leftFlower.position.y), leftFlower.heading)
                .strafeToSplineHeading(leftFlower.position, leftFlower.heading)
                .strafeToConstantHeading(shootPose1.position)
                .stopAndAdd(bot.shooter.shootPollen(4))
                .stopAndAdd(new InstantAction(bot.intake::upWxyz))
                .splineToSplineHeading(partnerIntake, Math.toRadians(0))
                .splineToSplineHeading(
                        new Pose2d(partnerIntake.position.x + 5, partnerIntake.position.y, partnerIntake.heading.log()),
                        Math.toRadians(0),
                        bot.drive.defaultVelConstraint,
                        new ProfileAccelConstraint(-20, 40)
                )
                .stopAndAdd(new SleepAction(0.5));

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
