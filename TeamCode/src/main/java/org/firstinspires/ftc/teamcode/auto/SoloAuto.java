package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Poses.garden;
import static org.firstinspires.ftc.teamcode.auto.Poses.leftFlower;
import static org.firstinspires.ftc.teamcode.auto.Poses.park;
import static org.firstinspires.ftc.teamcode.auto.Poses.partnerIntake;
import static org.firstinspires.ftc.teamcode.auto.Poses.rightFlower;
import static org.firstinspires.ftc.teamcode.auto.Poses.shoot1;
import static org.firstinspires.ftc.teamcode.auto.Poses.shoot2;
import static org.firstinspires.ftc.teamcode.auto.Poses.shoot3;
import static org.firstinspires.ftc.teamcode.auto.Poses.shoot4;
import static org.firstinspires.ftc.teamcode.auto.Poses.shoot5;
import static org.firstinspires.ftc.teamcode.auto.Poses.start;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.NullAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.Bot;
import org.firstinspires.ftc.teamcode.subsystems.BotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.sensors.Webcam.Alliance;
import org.firstinspires.ftc.teamcode.util.CustomActions;

import java.util.Arrays;

@Autonomous(name = "Solo Auto", group = "Auto")
public class SoloAuto extends BotOpMode {
    private Action auto;
    private TrajectoryActionBuilder builder;

    public static class AutoConfig {
        public static final int NUM_FLAGS = 2;

        public boolean computerVision = true;
        public boolean partnerIntake = true;
        public Alliance alliance = Alliance.RED;
    }

    private int selectedFlag = 0;
    private final AutoConfig config = new AutoConfig();

    private Action finishSegment(TrajectoryActionBuilder segment) {
        segment = segment.endTrajectory();
        Action action = segment.build();
        builder = segment.fresh();
        return action;
    }

    public Action delayUntilFull(double maxTime) {
        return new CustomActions.WaitUntilAction(
                () -> bot.rampSensors.getPollenCount() == 4,
                0,
                maxTime
        );
    }

    public VelConstraint limitVelocity(double maxVelocity) {
        return new MinVelConstraint(
                Arrays.asList(
                    bot.drive.defaultVelConstraint,
                    new TranslationalVelConstraint(maxVelocity)
                )
        );
    }

    public Action firstShot() {
        return finishSegment(
                builder
                .stopAndAdd(() -> bot.shooter.enable())
                .stopAndAdd(() -> bot.intake.intake())
                .strafeTo(shoot1.position)
                .stopAndAdd(bot.shooter.shootPollen(4))
        );
    }

    public Action garden() {
        return finishSegment(
                builder
                .setTangent(Math.toRadians(180))
                .strafeToLinearHeading(
                        new Vector2d(garden.position.x - 1.5, garden.position.y + 2),
                        Math.toRadians(-15),
                        limitVelocity(30)
                )
                .strafeToLinearHeading(garden.position, garden.heading)
                .stopAndAdd(delayUntilFull(0.1))
        );
    }

    public Action moveAcrossFieldAndSecondShot() {
        return finishSegment(
                builder
                .setTangent(Math.toRadians(160))
                .splineToSplineHeading(new Pose2d(24, -41, Math.toRadians(180)), Math.toRadians(180))
                .afterTime(1, () -> bot.intake.downWxyz())
                .splineToConstantHeading(new Vector2d(-24, -41), Math.toRadians(180))
                .splineToConstantHeading(shoot2.position, Math.toRadians(135))
                .stopAndAdd(bot.shooter.shootPollen(4))
        );
    }

    public Action leftFlowerAndThirdShot() {
        return finishSegment(
                builder
                .strafeToLinearHeading(leftFlower.position, leftFlower.heading)
                .strafeToLinearHeading(
                        new Vector2d(leftFlower.position.x + 1.25, leftFlower.position.y),
                        leftFlower.heading
                )
                .strafeToLinearHeading(leftFlower.position, leftFlower.heading)
                .strafeToLinearHeading(
                        new Vector2d(leftFlower.position.x + 1.25, leftFlower.position.y),
                        leftFlower.heading
                )
                .strafeToLinearHeading(leftFlower.position, leftFlower.heading)
                .stopAndAdd(delayUntilFull(0.25))
                .strafeToLinearHeading(
                        shoot3.position,
                        shoot3.heading
                )
                .stopAndAdd(bot.shooter.shootPollen(4))
        );
    }

    public Action partnerIntake() {
        if (!config.partnerIntake) {
            return new NullAction();
        }

        return finishSegment(
                builder
                .setTangent(Math.toRadians(0))
                .afterTime(0.8, () -> bot.intake.upWxyz())
                .splineToSplineHeading(
                        partnerIntake,
                        Math.toRadians(270),
                        limitVelocity(30)
                )
                .stopAndAdd(delayUntilFull(0.25))
        );
    }

    public Action moveAcrossFieldAndFourthShot() {
        if (config.partnerIntake) {
            return finishSegment(
                    builder
                    .setTangent(Math.toRadians(90))
                    .splineToSplineHeading(new Pose2d(-18, -41, Math.toRadians(270)), Math.toRadians(0))
                    .splineToConstantHeading(new Vector2d(24, -41), Math.toRadians(0))
                    .splineToConstantHeading(shoot4.position, Math.toRadians(45))
                    .stopAndAdd(bot.shooter.shootPollen(4))
            );
        } else {
            // TODO: path to right flower and then shoot
            return new NullAction();
        }
    }

    public Action rightFlowerAndFifthShot() {
        if (!config.partnerIntake) {
            return new NullAction();
        }

        return finishSegment(
                builder
                .setTangent(Math.toRadians(225))
                .afterTime(0.01, () -> bot.intake.downWxyz())
                .splineToLinearHeading(
                        new Pose2d(rightFlower.position.x, rightFlower.position.y + 5, rightFlower.heading.log()),
                        Math.toRadians(270),
                        limitVelocity(25)
                )
                .splineToLinearHeading(
                        rightFlower,
                        Math.toRadians(270),
                        limitVelocity(25)
                )
                .strafeToLinearHeading(
                        new Vector2d(rightFlower.position.x, rightFlower.position.y + 1.25),
                        rightFlower.heading,
                        limitVelocity(25)
                )
                .strafeToLinearHeading(
                        rightFlower.position, rightFlower.heading,
                        limitVelocity(25)
                )
                .strafeToLinearHeading(
                        new Vector2d(rightFlower.position.x, rightFlower.position.y + 1.25),
                        rightFlower.heading,
                        limitVelocity(25)
                )
                .strafeToLinearHeading(
                        rightFlower.position, rightFlower.heading,
                        limitVelocity(30)
                )
                .stopAndAdd(delayUntilFull(0.25))
                .setTangent(Math.toRadians(90))
                .splineToLinearHeading(
                        new Pose2d(rightFlower.position.x, rightFlower.position.y + 5, rightFlower.heading.log()),
                        Math.toRadians(90)
                )
                .afterTime(0.5, () -> bot.intake.upWxyz())
                .splineToLinearHeading(shoot5, Math.toRadians(45))
                .stopAndAdd(bot.shooter.shootPollen(4))
        );
    }

    public Action park() {
        return finishSegment(builder
                .setTangent(Math.toRadians(225))
                .splineToConstantHeading(new Vector2d(24, -48), Math.toRadians(225))
                .splineToConstantHeading(
                        park.position,
                        Math.toRadians(180),
                        limitVelocity(40)
                ));
    }

    @Override
    public void init() {
        Bot.storedPose = null;
        super.init();
        if (config.computerVision) {
            bot.initWebcam(config.alliance);
        }
        bot.drive.localizer.setPose(start);
        builder = bot.drive.actionBuilder(start);

        auto = new SequentialAction(
                firstShot(),
                garden(),
                moveAcrossFieldAndSecondShot(),
                leftFlowerAndThirdShot(),
                partnerIntake(),
                moveAcrossFieldAndFourthShot(),
                rightFlowerAndFifthShot(),
                park()
        );
    }

    @Override
    public void init_loop() {
        super.init_loop();

        telemetry.addData("Solo Auto/Alliance", config.alliance);
        telemetry.addLine("Press Y to switch alliance");

        telemetry.addData(
                (selectedFlag == 0 ? "[SELECTED]" : " ") + "Solo Auto/Computer vision",
                config.computerVision
        );
        telemetry.addData(
                (selectedFlag == 1 ? "[SELECTED]" : " ") + "Solo Auto/Partner intake",
                config.partnerIntake
        );
        telemetry.addLine("Press Up/Down to change selected flag");
        telemetry.addLine("Press X to update flag");

        if (gamepad1.yWasPressed()) {
            config.alliance = config.alliance == Alliance.RED ? Alliance.BLUE : Alliance.RED;
        }

        if (gamepad1.dpadUpWasPressed()) {
            selectedFlag++;
        } else if (gamepad1.dpadDownWasPressed()) {
            selectedFlag--;
        }

        if (selectedFlag > AutoConfig.NUM_FLAGS - 1) {
            selectedFlag = 0;
        }

        if (selectedFlag < 0) {
            selectedFlag = AutoConfig.NUM_FLAGS - 1;
        }

        if (gamepad1.xWasPressed()) {
            switch (selectedFlag) {
                case 0:
                    config.computerVision = !config.computerVision;
                    break;
                case 1:
                    config.partnerIntake = !config.partnerIntake;
                    break;
            }
        }

        if (config.computerVision) {
            bot.initWebcam(config.alliance);
            bot.webcam.periodic();
        } else {
            bot.closeWebcam();
        }
    }

    @Override
    public void start() {
        super.start();

        bot.drive.localizer.setPose(start);
        schedule(auto);
    }
}
