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
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.teamcode.subsystems.BotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.sensors.Webcam;
import org.firstinspires.ftc.teamcode.subsystems.sensors.Webcam.Alliance;
import org.firstinspires.ftc.teamcode.util.ColorUtils;
import org.firstinspires.ftc.teamcode.util.CustomActions;
import org.firstinspires.ftc.vision.VisionPortal;

import java.util.Arrays;
import java.util.concurrent.TimeUnit;

@Autonomous(name = "Solo Auto", group = "Auto")
@Config
public class SoloAuto extends BotOpMode {
    private Action auto;
    private TrajectoryActionBuilder builder;

    public static class AutoConfig {
        public static final int NUM_FLAGS = 1;

        public boolean computerVision = true;
        public Alliance alliance = Alliance.RED;
    }

    private int selectedFlag = 0;
    private final AutoConfig config = new AutoConfig();

    private enum HiveState {
        UNKNOWN,
        STANDING,
        TIPPED
    }

    private HiveState secondHiveState = HiveState.UNKNOWN;
    private boolean hiveTipFlashActive = false;
    private final ElapsedTime hiveTipFlashTimer = new ElapsedTime();

    public Action detectSecondHive() {
        return new SequentialAction(
                new InstantAction(() -> {
                    secondHiveState = HiveState.UNKNOWN;

                    if (config.computerVision && bot.webcam != null) {
                        bot.webcam.reset();
                    }
                }),
                new RaceAction(
                        packet -> {
                            if (!config.computerVision || bot.webcam == null) {
                                return false;
                            }
                            if (bot.webcam.isHiveUp()) {
                                secondHiveState = HiveState.STANDING;
                            } else if (bot.webcam.isTipping()) {
                                secondHiveState = HiveState.TIPPED;
                            }
                            return true;
                        },
                        new SleepAction(0.25)
                ),
                new InstantAction(() -> {
                    if (secondHiveState == HiveState.TIPPED) {
                        hiveTipFlashActive = true;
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
                        new Vector2d(leftFlower.position.x + 1.5, leftFlower.position.y),
                        leftFlower.heading
                )
                .strafeToLinearHeading(leftFlower.position, leftFlower.heading)
                .strafeToLinearHeading(
                        new Vector2d(leftFlower.position.x + 1.5, leftFlower.position.y),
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
        return finishSegment(
                builder
                .setTangent(Math.toRadians(0))
                .afterTime(0.5, () -> bot.intake.upWxyz())
                .splineToSplineHeading(
                        partnerIntake,
                        Math.toRadians(270),
                        limitVelocity(30)
                )
                .stopAndAdd(detectSecondHive())
        );
    }

    public Action moveAcrossFieldAndFourthShot() {
        return finishSegment(
                builder
                .setTangent(Math.toRadians(180))
                .splineToSplineHeading(new Pose2d(-18, -41, Math.toRadians(270)), Math.toRadians(0))
                .splineToConstantHeading(new Vector2d(24, -41), Math.toRadians(0))
                .splineToConstantHeading(shoot4.position, Math.toRadians(45))
                .stopAndAdd(bot.shooter.shootPollen(4))
        );
    }

    public Action rightFlowerAndFifthShot() {
        return finishSegment(
                builder
                .setTangent(Math.toRadians(225))
                .afterTime(0.01, () -> bot.intake.downWxyz())
                .splineToLinearHeading(
                        new Pose2d(rightFlower.position.x, rightFlower.position.y + 5, rightFlower.heading.log()),
                        Math.toRadians(270),
                        limitVelocity(20)
                )
                .splineToLinearHeading(
                        rightFlower,
                        Math.toRadians(270),
                        limitVelocity(20)
                )
                .strafeToLinearHeading(
                        new Vector2d(rightFlower.position.x, rightFlower.position.y + 1.5),
                        rightFlower.heading,
                        limitVelocity(20)
                )
                .strafeToLinearHeading(
                        rightFlower.position, rightFlower.heading,
                        limitVelocity(20)
                )
                .strafeToLinearHeading(
                        new Vector2d(rightFlower.position.x, rightFlower.position.y + 1.5),
                        rightFlower.heading,
                        limitVelocity(20)
                )
                .strafeToLinearHeading(
                        rightFlower.position, rightFlower.heading,
                        limitVelocity(20)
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
        return finishSegment(
                builder
                .setTangent(Math.toRadians(225))
                .splineToSplineHeading(new Pose2d(24, -48, Math.toRadians(0)), Math.toRadians(225))
                .splineToConstantHeading(
                        park.position,
                        Math.toRadians(180),
                        limitVelocity(40)
                )
        );
    }

    public Action fourthShotWithPartner() {
        return finishSegment(
                builder
                .setTangent(Math.toRadians(90))
                .splineToConstantHeading(
                        shoot3.position,
                        Math.toRadians(180)
                )
                .stopAndAdd(bot.shooter.shootPollen(4))
        );
    }

    public Action rightFlowerAndFifthShotFromOppositeSide() {
        return finishSegment(
                builder
                .setTangent(Math.toRadians(270))
                .splineToConstantHeading(new Vector2d(-18, -35), Math.toRadians(0))
                .afterTime(0.3, () -> bot.intake.downWxyz())
                .splineToConstantHeading(
                        new Vector2d(rightFlower.position.x, rightFlower.position.y + 5),
                        Math.toRadians(270)
                )
                .splineToLinearHeading(
                        rightFlower,
                        Math.toRadians(270),
                        limitVelocity(20)
                )
                .strafeToLinearHeading(
                        new Vector2d(rightFlower.position.x, rightFlower.position.y + 1.5),
                        rightFlower.heading,
                        limitVelocity(20)
                )
                .strafeToLinearHeading(
                        rightFlower.position, rightFlower.heading,
                        limitVelocity(20)
                )
                .strafeToLinearHeading(
                        new Vector2d(rightFlower.position.x, rightFlower.position.y + 1.5),
                        rightFlower.heading,
                        limitVelocity(20)
                )
                .strafeToLinearHeading(
                        rightFlower.position, rightFlower.heading,
                        limitVelocity(20)
                )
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

    @Override
    public void init() {
        super.init();
        if (config.computerVision) {
            bot.initWebcam(config.alliance);
        }
        bot.drive.localizer.setPose(start);
        builder = bot.drive.actionBuilder(start);

        Action opening = new SequentialAction(
                firstShot(),
                garden(),
                moveAcrossFieldAndSecondShot(),
                leftFlowerAndThirdShot(),
                partnerIntake()
        );

        TrajectoryActionBuilder branchStart = builder;

        Action tippedHive = new SequentialAction(
                moveAcrossFieldAndFourthShot(),
                rightFlowerAndFifthShot(),
                park()
        );

        builder = branchStart;
        Action standingHive = new SequentialAction(
                fourthShotWithPartner(),
                rightFlowerAndFifthShotFromOppositeSide(),
                park()
        );

        auto = new SequentialAction(
                opening,
                new CustomActions.IfElseAction(
                        () -> secondHiveState != HiveState.STANDING,
                        tippedHive,
                        standingHive
                )
        );
    }
    boolean camUp = false;
    @Override
    public void init_loop() {
        if(!camUp){
            if(bot.visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING){
                ExposureControl exposureControl = bot.visionPortal.getCameraControl(ExposureControl.class);
                GainControl gainControl = bot.visionPortal.getCameraControl(GainControl.class);

                if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
                    exposureControl.setMode(ExposureControl.Mode.Manual);
                }
                // Set exposure duration (example: 15 ms to reduce motion blur)
                exposureControl.setExposure(250, TimeUnit.NANOSECONDS);
                gainControl.setGain(64);
                camUp = true;
            }
        }
        super.init_loop();


        if (gamepad1.yWasPressed()) {
            config.alliance = config.alliance == Alliance.RED ? Alliance.BLUE : Alliance.RED;
            if (bot.webcam != null) {
                bot.webcam.setAlliance(config.alliance);
            }
        }

        bot.display.setSolidColor(config.alliance == Alliance.RED
                ? ColorUtils.Color.RED : ColorUtils.Color.BLUE);
        bot.display.periodic();

        telemetry.addData("Solo Auto/Alliance", config.alliance);
        telemetry.addLine("Press Y to switch alliance");

        telemetry.addData(
                (selectedFlag == 0 ? "[SELECTED]" : " ") + "Solo Auto/Computer vision",
                config.computerVision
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
                    if (config.computerVision) {
                        bot.initWebcam(config.alliance);
                    } else {
                        bot.closeWebcam();
                    }
                    break;
            }
        }
    }

    @Override
    public void start() {
        super.start();

        bot.display.setSolidColor(ColorUtils.Color.NONE);
        bot.display.periodic();

        bot.drive.localizer.setPose(start);
        schedule(auto);
    }

    @Override
    public void loop() {
        if (hiveTipFlashActive && hiveTipFlashTimer.milliseconds() >= 1000) {
            bot.display.setSolidColor(ColorUtils.Color.NONE);
            hiveTipFlashActive = false;
        }

        telemetry.addData("Solo Auto/Second hive", secondHiveState);

        super.loop();
    }
}
