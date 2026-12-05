package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Poses.garden;
import static org.firstinspires.ftc.teamcode.auto.Poses.leftFlower;
import static org.firstinspires.ftc.teamcode.auto.Poses.park;
import static org.firstinspires.ftc.teamcode.auto.Poses.partnerIntake;
import static org.firstinspires.ftc.teamcode.auto.Poses.rightFlower;
import static org.firstinspires.ftc.teamcode.auto.Poses.shoot1;
import static org.firstinspires.ftc.teamcode.auto.Poses.shoot2;
import static org.firstinspires.ftc.teamcode.auto.Poses.start;

import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.TurnConstraints;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;

import org.firstinspires.ftc.teamcode.auto.config.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Bot;
import org.firstinspires.ftc.teamcode.util.RRActions;

import java.util.Vector;

@Autonomous(name = "Solo Auto", group = "Auto")
public class SoloAuto extends LinearOpMode {
    private Bot bot;

    public Action delayUntilFull(double maxTime) {
        return new RRActions.WaitUntilAction(() -> bot.rampSensors.getPollenCount() == 4, 0, maxTime);
    }

    private void runAuto() {
        bot.drive.localizer.setPose(start);

        TrajectoryActionBuilder builder = bot.drive.actionBuilder(start)
                .stopAndAdd(
                        new SequentialAction(
                            new InstantAction(bot.shooter::enable),
                            new InstantAction(bot.intake::intake)
                        )
                )
                .strafeTo(new Vector2d(start.position.x - 10, start.position.y))
                .stopAndAdd(bot.shooter.shootPollen(4))

                .setTangent(Math.toRadians(180))
                .strafeToLinearHeading(
                        garden.position,
                        Math.toRadians(-15),
                        bot.drive.defaultVelConstraint,
                        new ProfileAccelConstraint(-30, 20)
                )
                .turnTo(Math.toRadians(5))
                .stopAndAdd(delayUntilFull(0.1))
                .turnTo(Math.toRadians(180),new TurnConstraints(2 * Math.PI,-2*Math.PI,2 * Math.PI))
                .afterTime(3, new InstantAction(bot.intake::downWxyz))
                .strafeToConstantHeading(shoot1.position)
                .stopAndAdd(bot.shooter.shootPollen(4))
                //.stopAndAdd(() -> MecanumDrive.preciseBraking = false)

                .strafeToLinearHeading(leftFlower.position, leftFlower.heading)
                .strafeToLinearHeading(new Vector2d(leftFlower.position.x + 1.25, leftFlower.position.y), leftFlower.heading)
                .strafeToLinearHeading(leftFlower.position, leftFlower.heading)
                .stopAndAdd(delayUntilFull(0.25))
                .strafeToLinearHeading(new Vector2d(leftFlower.position.x + 5, leftFlower.position.y), leftFlower.heading)
                .afterTime(0.8, new InstantAction(bot.intake::upWxyz))
                .stopAndAdd(bot.shooter.shootPollen(4))
//
                .setTangent(Math.toRadians(0))
                .splineToSplineHeading(
                        partnerIntake,
                        Math.toRadians(270),
                        bot.drive.defaultVelConstraint,
                        new ProfileAccelConstraint(-30, 20)
                )
                .stopAndAdd(delayUntilFull(0.25))
                .setTangent(Math.toRadians(90))
                .splineToConstantHeading(new Vector2d(-18, -44), Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(24, -44), Math.toRadians(0))
                .splineToConstantHeading(shoot2.position, Math.toRadians(45))
                .stopAndAdd(bot.shooter.shootPollen(4))
                .afterTime(0.01, new InstantAction(bot.intake::downWxyz))
                .setTangent(Math.toRadians(225))
                .splineToLinearHeading(new Pose2d(rightFlower.position.x, rightFlower.position.y + 5, rightFlower.heading.log()), Math.toRadians(270))
                .splineToLinearHeading(rightFlower, Math.toRadians(270))
                .strafeToLinearHeading(
                        new Vector2d(rightFlower.position.x, rightFlower.position.y + 1.25),
                        rightFlower.heading
                )
                .strafeToLinearHeading(
                        rightFlower.position, rightFlower.heading,
                        new TranslationalVelConstraint(5),
                        new ProfileAccelConstraint(-30, 20)
                )
                .stopAndAdd(delayUntilFull(0.25))
                .setTangent(Math.toRadians(90))
                .splineToLinearHeading(new Pose2d(rightFlower.position.x, rightFlower.position.y + 5, rightFlower.heading.log()), Math.toRadians(90))
                .afterTime(0.5, new InstantAction(bot.intake::upWxyz))
                .splineToLinearHeading(shoot2, Math.toRadians(45))
                .stopAndAdd(bot.shooter.shootPollen(4))
                .setTangent(Math.toRadians(225))
                .splineToConstantHeading(new Vector2d(24, -48), Math.toRadians(225))
                .splineToConstantHeading(
                        park.position,
                        Math.toRadians(180),
                        bot.drive.defaultVelConstraint,
                        new ProfileAccelConstraint(-30,10)
                )
        ;

       Actions.runBlocking(new RaceAction(bot.actionPeriodic(), builder.build()));
    }

    @Override
    public void runOpMode() throws InterruptedException {
        Bot.storedPose = null;
        bot = new Bot(hardwareMap, telemetry);
        GamepadEx driver = new GamepadEx(gamepad1);

        try {
            while (opModeInInit()) {
                driver.readButtons();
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
