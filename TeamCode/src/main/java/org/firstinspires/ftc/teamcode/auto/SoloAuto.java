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

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.NullAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.BotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.sensors.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.sensors.Limelight.Alliance;
import org.firstinspires.ftc.teamcode.util.ColorUtils;
import org.firstinspires.ftc.teamcode.util.CustomActions;

import java.util.Arrays;

@Autonomous(name = "Solo Auto", group = "Auto")
@Config
public class SoloAuto extends BotOpMode {
    private Action auto;
    private TrajectoryActionBuilder builder;

    public static class AutoConfig {
        public static final int NUM_FLAGS = 2;

        public boolean partnerIntake = true;
        public boolean computerVision = true;
    }

    private int selectedFlag = 0;
    private final AutoConfig config = new AutoConfig();

    private enum HiveState {
        STANDING,
        TIPPED
    }

    private HiveState secondHiveState = HiveState.STANDING;
    private boolean hiveTipFlash = false;
    private final ElapsedTime hiveTipFlashTimer = new ElapsedTime();

    public Action detectSecondHive() {
        return new SequentialAction(
                new InstantAction(() -> {
                    secondHiveState = HiveState.STANDING;

                    if (config.computerVision && bot.limelight != null) {
                        bot.limelight.reset();
                    }
                }),
                new CustomActions.IfElseAction(
                        () -> config.computerVision && bot.limelight != null,
                        new SleepAction(0.75),
                        new NullAction()
                ),
                new InstantAction(() -> {
                    if (bot.limelight != null && bot.limelight.isTipping()) {
                        secondHiveState = HiveState.TIPPED;
                    }

                    if (secondHiveState == HiveState.TIPPED) {
                        hiveTipFlash = true;
                        hiveTipFlashTimer.reset();
                        bot.display.setSolidColor(ColorUtils.Color.GREEN);
                        bot.display.periodic();
                    }
                })
        );
    }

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
                .stopAndAdd(() -> bot.intake.upWxyz())
                .stopAndAdd(() -> bot.intake.closeGate())
                .stopAndAdd(() -> bot.shooter.enable())
                .stopAndAdd(() -> bot.intake.enableAntijam())
                .stopAndAdd(() -> bot.intake.intake())
                .strafeTo(shoot1.position)
                .stopAndAdd(bot.shooter.shootPollen(4))
        );
    }

    public Action garden() {
        return finishSegment(
                builder
                .setTangent(Math.toRadians(180))
                .stopAndAdd(() -> bot.intake.disableAntijam())
                .strafeToLinearHeading(
                        new Vector2d(garden.position.x - 1.5, garden.position.y + 2),
                        Math.toRadians(-15),
                        limitVelocity(30)
                )
                .strafeToLinearHeading(garden.position, garden.heading)
                .stopAndAdd(new SleepAction(0.25))
        );
    }

    public Action moveAcrossFieldAndSecondShot() {
        return finishSegment(
                builder
                .stopAndAdd(() -> Shooter.interpolationOffset -= 20)
                .setTangent(Math.toRadians(160))
                .splineToSplineHeading(new Pose2d(24, -38, Math.toRadians(180)), Math.toRadians(180))
                .afterTime(0.5, () -> bot.intake.enableAntijam())
                .afterTime(1, () -> bot.intake.downWxyz())
                .splineToConstantHeading(new Vector2d(-24, -38), Math.toRadians(180))
                .splineToConstantHeading(shoot2.position, Math.toRadians(135))
                .stopAndAdd(bot.shooter.shootPollen(4))
        );
    }

    public Action leftFlowerAndThirdShot() {
        return finishSegment(
                builder
                .strafeToLinearHeading(leftFlower.position, leftFlower.heading)
                .stopAndAdd(new SleepAction(0.25))
                .strafeToLinearHeading(
                        new Vector2d(leftFlower.position.x + 0.5, leftFlower.position.y),
                        leftFlower.heading
                )
                .strafeToLinearHeading(leftFlower.position, leftFlower.heading)
                .stopAndAdd(new SleepAction(0.25))
                .strafeToLinearHeading(
                        shoot3.position,
                        shoot3.heading
                )
                .stopAndAdd(bot.shooter.shootPollen(4))
                .stopAndAdd(() -> Shooter.interpolationOffset += 20)
        );
    }

    public Action partnerIntake() {
        return finishSegment(
                builder
                .setTangent(Math.toRadians(270))
                .afterTime(0.5, () -> bot.intake.upWxyz())
                .splineToSplineHeading(
                        partnerIntake,
                        Math.toRadians(270),
                        limitVelocity(45)
                )
                .setTangent(Math.toRadians(90))
                .splineToConstantHeading(
                        shoot3.position,
                        Math.toRadians(90)
                )
        );
    }

    public Action noPartnerIntake() {
        return finishSegment(
                builder
                .stopAndAdd(() -> bot.intake.upWxyz())
                .turnTo(Math.toRadians(270))
        );
    }

    public Action moveAcrossFieldAndFourthShot() {
        return finishSegment(
                builder
                .setTangent(Math.toRadians(45))
                .splineToSplineHeading(new Pose2d(-24, -9, Math.toRadians(180)), Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(24, -9), Math.toRadians(0))
                .splineToSplineHeading(shoot4, Math.toRadians(315))
                .stopAndAdd(new CustomActions.IfElseAction(
                        () -> config.partnerIntake,
                        bot.shooter.shootPollen(4)
                ))
        );
    }

    public Action rightFlowerAndFifthShot() {
        return finishSegment(
                builder
                .setTangent(Math.toRadians(225))
                .afterTime(0.01, () -> bot.intake.downWxyz())
                .splineToSplineHeading(
                        new Pose2d(rightFlower.position.x, rightFlower.position.y + 7.5, rightFlower.heading.log()),
                        Math.toRadians(270)
                )
                .splineToConstantHeading(
                        rightFlower.position,
                        Math.toRadians(270)
                )
                .stopAndAdd(new SleepAction(0.25))
                .strafeToLinearHeading(
                        new Vector2d(rightFlower.position.x, rightFlower.position.y + 0.5),
                        rightFlower.heading
                )
                .strafeToLinearHeading(
                        rightFlower.position, rightFlower.heading
                )
                .stopAndAdd(new SleepAction(0.25))
                .setTangent(Math.toRadians(90))
                .splineToConstantHeading(
                        new Vector2d(rightFlower.position.x, rightFlower.position.y + 7.5),
                        Math.toRadians(90)
                )
                .afterTime(2, () -> bot.intake.upWxyz())
                .splineToConstantHeading(shoot5.position, Math.toRadians(45))
                .stopAndAdd(bot.shooter.shootPollen(4))
        );
    }

    public Action park() {
        return finishSegment(
                builder
                .setTangent(Math.toRadians(225))
                .splineToSplineHeading(new Pose2d(24, -48, Math.toRadians(0)), Math.toRadians(180))
                .splineToConstantHeading(
                        park.position,
                        Math.toRadians(180)
                )
        );
    }

    public Action fourthShotWithPartner() {
        return finishSegment(
                builder
                .stopAndAdd(bot.shooter.shootPollen(4))
        );
    }

    public Action rightFlowerFromOppositeSide() {
        return finishSegment(
                builder
                .setTangent(Math.toRadians(270))
                .splineToConstantHeading(new Vector2d(-18, -35), Math.toRadians(0))
                .afterTime(0.3, () -> bot.intake.downWxyz())
                .splineToConstantHeading(
                        new Vector2d(rightFlower.position.x, rightFlower.position.y + 7.5),
                        Math.toRadians(270)
                )
                .splineToLinearHeading(
                        rightFlower,
                        Math.toRadians(270)
                )
                .stopAndAdd(new SleepAction(0.25))
                .strafeToLinearHeading(
                        new Vector2d(rightFlower.position.x, rightFlower.position.y + 0.5),
                        rightFlower.heading
                )
                .strafeToLinearHeading(
                        rightFlower.position, rightFlower.heading
                )
                .stopAndAdd(new SleepAction(0.25))
        );
    }

    public Action rightFlowerToRightShotWithPartner() {
        return finishSegment(
                builder
                .setTangent(Math.toRadians(90))
                .splineToLinearHeading(
                        new Pose2d(rightFlower.position.x, rightFlower.position.y + 7.5, rightFlower.heading.log()),
                        Math.toRadians(90)
                )
                .afterTime(0.5, () -> bot.intake.upWxyz())
                .splineToLinearHeading(shoot5, Math.toRadians(45))
                .stopAndAdd(bot.shooter.shootPollen(4))
        );
    }

    public Action rightFlowerToLeftShot() {
        return finishSegment(
                builder
                .setTangent(Math.toRadians(90))
                .splineToConstantHeading(
                        new Vector2d(rightFlower.position.x, rightFlower.position.y + 7.5),
                        Math.toRadians(90)
                )
                .afterTime(0.5, () -> bot.intake.upWxyz())
                .splineToConstantHeading(new Vector2d(-18, -39), Math.toRadians(180))
                .splineToConstantHeading(shoot3.position, Math.toRadians(90))
                .stopAndAdd(bot.shooter.shootPollen(4))
        );
    }

    public Action rightFlowerToRightShot() {
        return finishSegment(
                builder
                .setTangent(Math.toRadians(90))
                .splineToConstantHeading(
                        new Vector2d(rightFlower.position.x, rightFlower.position.y + 7.5),
                        Math.toRadians(90)
                )
                .afterTime(0.5, () -> bot.intake.upWxyz())
                .splineToConstantHeading(shoot5.position, Math.toRadians(45))
                .stopAndAdd(bot.shooter.shootPollen(4))
        );
    }

    public Action parkFromLeft() {
        return finishSegment(
                builder
                .setTangent(Math.toRadians(315))
                .splineToSplineHeading(park, Math.toRadians(270))
        );
    }

    @Override
    public void init() {
        super.init();
        bot.drive.localizer.setPose(start);
        builder = bot.drive.actionBuilder(start);

        Action opening = new SequentialAction(
                firstShot(),
                garden(),
                moveAcrossFieldAndSecondShot(),
                leftFlowerAndThirdShot()
        );

        TrajectoryActionBuilder partnerStart = builder;
        Action withPartner = partnerIntake();
        TrajectoryActionBuilder branchStart = builder;
        builder = partnerStart;
        Action withoutPartner = noPartnerIntake();

        builder = branchStart;

        Action tippedHiveWithPartner = new SequentialAction(
                moveAcrossFieldAndFourthShot(),
                rightFlowerAndFifthShot(),
                park()
        );

        builder = branchStart;
        Action standingHiveWithPartner = new SequentialAction(
                fourthShotWithPartner(),
                rightFlowerFromOppositeSide(),
                rightFlowerToRightShotWithPartner(),
                park()
        );

        builder = branchStart;
        Action collectWithoutPartner = rightFlowerFromOppositeSide();
        TrajectoryActionBuilder flowerExit = builder;

        Action tippedHiveWithoutPartner = new SequentialAction(
                rightFlowerToRightShot(),
                park()
        );

        builder = flowerExit;
        Action standingHiveWithoutPartner = new SequentialAction(
                rightFlowerToLeftShot(),
                parkFromLeft()
        );

        auto = new SequentialAction(
                opening,
                new CustomActions.IfElseAction(
                        () -> config.partnerIntake,
                        new SequentialAction(
                                withPartner,
                                detectSecondHive(),
                                new CustomActions.IfElseAction(
                                        () -> secondHiveState == HiveState.TIPPED,
                                        tippedHiveWithPartner,
                                        standingHiveWithPartner
                                )
                        ),
                        new SequentialAction(
                                withoutPartner,
                                detectSecondHive(),
                                collectWithoutPartner,
                                new CustomActions.IfElseAction(
                                        () -> secondHiveState == HiveState.TIPPED,
                                        tippedHiveWithoutPartner,
                                        standingHiveWithoutPartner
                                )
                        )
                )
        );
    }

    @Override
    public void init_loop() {
        super.init_loop();

        if (gamepad1.yWasPressed()) {
            Limelight.alliance = Limelight.alliance == Alliance.RED ? Alliance.BLUE : Alliance.RED;
        }

        bot.display.setSolidColor(Limelight.alliance == Alliance.RED
                ? ColorUtils.Color.RED : ColorUtils.Color.BLUE);
        bot.display.periodic();

        telemetry.addData("Solo Auto/Alliance", Limelight.alliance);
        telemetry.addLine("Press Y to switch alliance");

        telemetry.addData(
                (selectedFlag == 0 ? "[SELECTED] " : " ") + "Solo Auto/Computer vision",
                config.computerVision
        );
        telemetry.addData(
                (selectedFlag == 1 ? "[SELECTED] " : " ") + "Solo Auto/Partner intake",
                config.partnerIntake
        );
        telemetry.addLine("Press Up/Down to change selected flag");
        telemetry.addLine("Press X to update flag");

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
    }

    @Override
    public void start() {
        super.start();

        if (config.computerVision) {
            bot.initLimelight();
            bot.limelight.init();
        }

        bot.display.setSolidColor(ColorUtils.Color.NONE);
        bot.display.periodic();

        bot.drive.localizer.setPose(start);
        schedule(auto);
    }

    @Override
    public void loop() {
        if (hiveTipFlash && hiveTipFlashTimer.milliseconds() > 1000) {
            bot.display.setSolidColor(ColorUtils.Color.NONE);
            hiveTipFlash = false;
        }

        telemetry.addData("Solo Auto/Second hive", secondHiveState);

        super.loop();
    }
}
