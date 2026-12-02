package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Poses.*;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.TurnConstraints;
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

    private void runAuto() {
        bot.drive.localizer.setPose(startPose);

        TrajectoryActionBuilder builder = bot.drive.actionBuilder(startPose)
                .stopAndAdd(
                        new SequentialAction(
                            new InstantAction(bot.shooter::enable),
                            new InstantAction(bot.intake::intake)
                        )
                )
                .strafeTo(new Vector2d(startPose.position.x - 10, startPose.position.y))
                .stopAndAdd(bot.shooter.shootPollen(4))
                .setTangent(Math.toRadians(270))
                .splineToSplineHeading(gardenPose, Math.toRadians(-5))
                .strafeToConstantHeading(new Vector2d(gardenPose.position.x - 2, gardenPose.position.y))
                .strafeToConstantHeading(new Vector2d(gardenPose.position.x, gardenPose.position.y))
                .stopAndAdd(new SleepAction(0.5))
                .splineToConstantHeading(new Vector2d(48, -40), Math.toRadians(180))
                .splineToConstantHeading(new Vector2d(-24, -40), Math.toRadians(180))
                .afterTime(0.4, new InstantAction(bot.intake::downWxyz))
                .splineToLinearHeading(shootPose1, Math.toRadians(90))
                .stopAndAdd(bot.shooter.shootPollen(4))
                .strafeToLinearHeading(leftFlower.position, leftFlower.heading)
                .strafeToLinearHeading(new Vector2d(leftFlower.position.x + 1.25, leftFlower.position.y), leftFlower.heading)
                .strafeToLinearHeading(leftFlower.position, leftFlower.heading)
                .strafeToLinearHeading(new Vector2d(leftFlower.position.x + 1.25, leftFlower.position.y), leftFlower.heading)
                .strafeToLinearHeading(leftFlower.position, leftFlower.heading)
                //.strafeToConstantHeading(shootPose1.position)
                .stopAndAdd(new SleepAction(0.5))
                .afterTime(2, new InstantAction(bot.intake::upWxyz))
                .stopAndAdd(bot.shooter.shootPollen(4))
                .setTangent(Math.toRadians(270))
                .splineToSplineHeading(
                        partnerIntake,
                        Math.toRadians(0),
                        bot.drive.defaultVelConstraint,
                        new ProfileAccelConstraint(-10, 10)
                )
                .splineToSplineHeading(
                        new Pose2d(partnerIntake.position.x + 5, partnerIntake.position.y, partnerIntake.heading.log()),
                        Math.toRadians(0),
                        bot.drive.defaultVelConstraint,
                        new ProfileAccelConstraint(-10, 10)
                )
                .stopAndAdd(new SleepAction(0.5))
                .splineToLinearHeading(new Pose2d(-30, -40, Math.toRadians(0)), Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(24, -40), Math.toRadians(0))
                .splineToConstantHeading(shootPose2.position, Math.toRadians(45))
                .stopAndAdd(bot.shooter.shootPollen(4))
                .afterTime(0.01, new InstantAction(bot.intake::downWxyz))
                .setTangent(Math.toRadians(225))
                .splineToLinearHeading(new Pose2d(rightFlower.position.x, rightFlower.position.y + 10, rightFlower.heading.log()), Math.toRadians(270))
                .strafeToLinearHeading(rightFlower.position, rightFlower.heading)
                .strafeToLinearHeading(new Vector2d(rightFlower.position.x, rightFlower.position.y + 1.25), rightFlower.heading)
                .strafeToLinearHeading(rightFlower.position, rightFlower.heading)
                .strafeToLinearHeading(new Vector2d(rightFlower.position.x, rightFlower.position.y + 1.25), rightFlower.heading)
                .strafeToLinearHeading(rightFlower.position, rightFlower.heading)
                .stopAndAdd(new SleepAction(0.5))
                .setTangent(Math.toRadians(90))
                .splineToLinearHeading(new Pose2d(rightFlower.position.x, rightFlower.position.y + 10, rightFlower.heading.log()), Math.toRadians(90))
                .afterTime(0.5, new InstantAction(bot.intake::upWxyz))
                .splineToLinearHeading(shootPose2, Math.toRadians(45))
                .stopAndAdd(bot.shooter.shootPollen(4));

       Actions.runBlocking(new RaceAction(bot.actionPeriodic(), builder.build()));
    }

    @Override
    public void runOpMode() throws InterruptedException {
        bot = new Bot(hardwareMap, telemetry);
        GamepadEx driver = new GamepadEx(gamepad1);

        try {
            while (opModeInInit()) {
                driver.readButtons();

                telemetry.addLine("Press right bumper to build");
                telemetry.update();
            }

            waitForStart();
            if (isStopRequested()) return;

            runAuto();
        } finally {
            bot.stop();
        }
    }
}
