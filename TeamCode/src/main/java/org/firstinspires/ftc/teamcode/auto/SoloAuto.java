package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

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
                        getStartingPose(),
                        poseFactory.of(58, 11, 0),
                        poseFactory.of(13.710 / 2, 2.559 + (13.780 / 2), 0)
                ).heading(
                        Interpolator.piecewise()
                                .until(0.5, Interpolator.constant(Math.toRadians(270)))
                                .until(1, Interpolator.constant(Math.toRadians(270)))
                )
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
                        poseFactory.of(24, 96, 0),
                        poseFactory.of(24, 120, 0)
                ).heading(
                        Interpolator.constant(Math.toRadians(90))
                )
        );
    }

    public Command getPathFromOppositeSideToFlower() {
        return Command.NOOP;
    }

    public Command getPathFromStartingSideToFlower() {
        return Command.NOOP;
    }

    public Command getPathFromFlowerToOppositeSide() {
        return Command.NOOP;
    }

    public Command getPathFromOppositeSideToStartingSide() {
        return Command.NOOP;
    }

    public Command getPathFromOppositeSideToPark() {
        return Command.NOOP;
    }

    public Command getPathFromStartingSideToPark() {
        return Command.NOOP;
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
                waitUntilTip(),
                Groups.race(getGardenPath(), waitMs(4000)),
                conditional(
                        () -> shootingSide == ShootingSide.OPPOSITE,
                        getPathFromGardenToOppositeSide(),
                        getPathFromGardenToStartingSide()
                ),
                bot.shooter.shootPollen(4),
                waitUntilTip(),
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
                bot.shooter.shootPollen(4),
                waitUntilTip(),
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
