package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import android.graphics.ColorMatrix;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.BotOpMode;

@Autonomous(name = "Solo Auto", group = "Auto")
public class SoloAuto extends BotOpMode {
    public PoseFactory poseFactory = PoseFactory.degrees();

    public enum ShootingSide {
        START,
        OPPOSITE
    }

    public ShootingSide previousShootingSide = ShootingSide.START;
    public ShootingSide shootingSide = ShootingSide.START;
    private boolean tipSeen;

    @Override
    public void init() {
        super.init();
        bot.intake.stop();
        bot.intake.closeGate();
        bot.intake.upWxyz();
        bot.initWebcam();
    }

    public Pose getStartingPose() {
        return poseFactory.of(141.5 / 2 - 23.1 + (13.780 / 2), 13.710 / 2, 180);
    }

    public Command getGardenPath() {
        return follow(
                bot.follower,
                Paths.through(
                        poseFactory.of(58, 15, 0),
                        poseFactory.of(36,20,0),
                        poseFactory.of((13.0 / 2)+1, 2.559 + (13.780 / 2), 0)
                ).heading(
                        Interpolator.piecewise()
                                .until(0.33, Interpolator.constant(Math.toRadians(180)))
                                .until(0.66, Interpolator.constant(Math.toRadians(270)))
                                .until(1, Interpolator.constant(Math.toRadians(270)))
                ).with(Constants.foresightConfig.maxPathSpeed.at(0.8))
        );
    }

    public Command getPathFromGardenToStartingSide() {
        return follow(
                bot.follower,
                Paths.line(
                        poseFactory.of(13.710 / 2, 2.559 + (13.780 / 2), 0),
                        poseFactory.of(60, 24, 0)
                ).heading(
                        Interpolator.constant(0)
                )
        );
    }

    public Command getPathFromGardenToOppositeSide() {
        return follow(
                bot.follower,
                Paths.through(
                        poseFactory.of(13.710 / 2, 2.559 + (13.780 / 2), 0),
                        poseFactory.of(34, 96, 0),
                        poseFactory.of(47, 120, 0)
                ).heading(
                        Interpolator.constant(Math.toRadians(90))
                )
        );
    }

    public Command getPathFromOppositeSideToFlower() {
        return follow(
                bot.follower,
                Paths.line(
                        poseFactory.of(47,120,0),
                        poseFactory.of(47,141.5-14.49,0)
                ).heading(
                        Interpolator.constant(Math.toRadians(90))
                )
        );
    }

    public Command getPathFromStartingSideToFlower() {
        return follow(
                bot.follower,
                Paths.through(
                        poseFactory.of(60,24,0),
                        poseFactory.of(34,33,0),
                        poseFactory.of(34, 96, 0),
                        poseFactory.of(47, 120, 0)
                ).heading(
                        Interpolator.piecewise()
                                .until(0.25, Interpolator.constant(0))
                                .until(1, Interpolator.constant(90))
                )
        );
    }

    public Command getPathFromFlowerToOppositeSide() {
        return follow(
                bot.follower,
                Paths.line(
                poseFactory.of(47,141.5-14.49,0),
                poseFactory.of(47,120,0)
                ).heading(Interpolator.constant(Math.toRadians(90)))
        );
    }

    public Command getPathFromOppositeSideToStartingSide() {
        return follow(
                bot.follower,
                Paths.through(
                        poseFactory.of(47,120,0),
                        poseFactory.of(34,96,0),
                        poseFactory.of(34, 33, 0),
                        poseFactory.of(60, 24, 0)
                ).heading(
                        Interpolator.piecewise()
                                //TODO: fix ts
                                .until(0.25, Interpolator.constant(0))
                                .until(0.75,Interpolator.constant(Math.toRadians(90)))
                                .until(1, Interpolator.constant(0))
                )
        );
    }

    public Command getPathFromOppositeSideToFlower2() {
        return Command.NOOP;
    }

    public Command getPathFromStartingSideToFlower2() {
        return Command.NOOP;
    }

    public Command getPathFromFlower2ToOppositeSide() {
        return Command.NOOP;
    }

    public Command getPathFromFlower2ToStartingSide() {
        return Command.NOOP;
    }

    public Command getPathFromStartingSideToPreload() {
        return Command.NOOP;
    }

    public Command getPathFromOppositeSideToPreload() {
        return Command.NOOP;
    }

    public Command getPathFromPreloadToOppositeSide() {
        return Command.NOOP;
    }

    public Command getPathFromPreloadToStartingSide() {
        return Command.NOOP;
    }


    public Command getPathFromOppositeSideToPark() {
        return follow(
                bot.follower,
                Paths.line(
                        poseFactory.of(47,120,0),
                        poseFactory.of(10,117,0)
                ).heading(Interpolator.constant(Math.toRadians(0)))
                //could maybe just put wxyz down and not full bot in zone if that counts
        );
    }

    public Command getPathFromStartingSideToPark() {
        return follow(
                bot.follower,
                Paths.through(
                        poseFactory.of(60,24,0),
                        poseFactory.of(34,33,0),
                        poseFactory.of(9, 98, 0)
                ).heading(
                        Interpolator.piecewise()
                                .until(0.33, Interpolator.constant(0))
                                .until(1, Interpolator.constant(90))
                )
        );
    }


    public Command waitUntilTip() {
        return sequential(
                instant(() -> {
                    bot.webcam.reset();
                    tipSeen = false;
                }),
                Groups.deadline(
                        Groups.race(waitUntil(() -> tipSeen), waitMs(1500)),
                        infinite(() -> {
                            bot.webcam.periodic();
                            tipSeen |= bot.webcam.isTipping();
                        })
                ),
                instant(() -> {
                    previousShootingSide = shootingSide;
                    if (tipSeen) {
                        shootingSide = shootingSide == ShootingSide.START
                                ? ShootingSide.OPPOSITE
                                : ShootingSide.START;
                    }
                })
        );
    }

    public Command autoCommand() {
        return sequential(
                bot.shooter.shootPollen(4),
                //waitUntilTip(),
                instant(bot.intake::intake),
                Groups.race(getGardenPath(), waitMs(4000)),
                waitMs(500),
                instant(bot.intake::stop),
                conditional(
                        () -> shootingSide == ShootingSide.OPPOSITE,
                        getPathFromGardenToOppositeSide(),
                        getPathFromGardenToOppositeSide()
             ),
                waitMs(500),
                bot.shooter.shootPollen(4),
                waitMs(500),
                instant(bot.intake::downWxyz),
                instant(bot.intake::intake),
                // waitUntilTip(),
                conditional(
                        () -> previousShootingSide == ShootingSide.OPPOSITE,
                        getPathFromOppositeSideToFlower(),
                        getPathFromStartingSideToFlower()
                ),

                conditional(
                        () -> shootingSide == ShootingSide.OPPOSITE,
                        getPathFromFlowerToOppositeSide(),
                        getPathFromOppositeSideToStartingSide() // impossible
                ),
                instant(bot.intake::upWxyz),
                instant(bot.intake::stop),
                waitMs(1500),
                bot.shooter.shootPollen(4),
                waitMs(100),
             //   waitUntilTip(),
                conditional(
                        () -> shootingSide == ShootingSide.OPPOSITE,
                        getPathFromOppositeSideToPark(),
                        getPathFromStartingSideToPark()
                )
        );
    }

    @Override
    public void start() {
        bot.follower.setPose(getStartingPose());
        Scheduler.schedule(autoCommand());
    }

    @Override
    public void stop() {
        bot.closeWebcam();
    }
}
