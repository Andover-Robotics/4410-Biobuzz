package org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Trigger;

import org.firstinspires.ftc.teamcode.subsystems.BotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.BooleanDebouncer;

@Config
public class BaseTeleOp extends BotOpMode {
    private final boolean isSolo;
    private GamepadEx gamepad1;
    private GamepadEx gamepad2;

    public BaseTeleOp(boolean solo) {
        super();

        this.isSolo = solo;
    }

    public static double driveCurveGain = 3.5;
    public static double maxAutoShootGoalRate = 1.5;

    private boolean sotmEnabled = true;
    private boolean autoShootEnabled = false;

    public static double botSettledTime = 125;
    private final BooleanDebouncer botSettledDebouncer = new BooleanDebouncer();

    private Side selectedSide = Side.NONE;
    private Side selectedShootSide;

    private int shootAmount = 4;
    private boolean shotInRange;

    @Override
    public void init() {
        super.init();
        gamepad1 = new GamepadEx(super.gamepad1);
        gamepad2 = new GamepadEx(super.gamepad2);
    }

    public static double driveCurve(double input) {
        return Math.pow(driveCurveGain, Math.abs(input) - 1) * input;
    }

    private void scheduleShot(int count) {
        Action shot = bot.shooter.shootPollen(count);

        schedule(packet -> {
            boolean wasShooting = bot.shooter.isShooting();
            boolean running = shot.run(packet);
            if (!wasShooting && bot.shooter.isShooting()) {
                shotInRange = true;
            }
            return running;
        });
    }

    @Override
    public void init_loop() {
        super.init_loop();
        gamepad1.readButtons();
        gamepad2.readButtons();

        telemetry.addData("TeleOp/Starting side", selectedSide);

        if (gamepad1.wasJustPressed(Button.A)) {
            switch (selectedSide) {
                case LEFT:
                    selectedSide = Side.RIGHT;
                    break;
                case RIGHT:
                    selectedSide = Side.NONE;
                    break;
                case NONE:
                    selectedSide = Side.LEFT;
                    break;
            }
        }
    }

    @Override
    public void start() {
        super.start();
        bot.intake.upWxyz();
        bot.intake.closeGate();

        resetToCorner(true, selectedSide);
        selectedShootSide = bot.drive.localizer.getPose().position.x < 0 ? Side.LEFT : Side.RIGHT;
        bot.intake.disableAntijam();
    }

    @Override
    public void loop() {
        gamepad1.readButtons();
        gamepad2.readButtons();

        GamepadEx operator = isSolo ? gamepad1 : gamepad2;

        Pose2d pose = bot.drive.localizer.getPose();

        if (operator.wasJustPressed(Button.LEFT_STICK_BUTTON)) {
            sotmEnabled = !sotmEnabled;
        }

        if (gamepad1.wasJustPressed(Button.RIGHT_BUMPER)) {
            autoShootEnabled = !autoShootEnabled;
        }

        boolean hasBall = bot.rampSensors.getPollenCount() >= 1;
        boolean full = bot.rampSensors.getPollenCount() == 4;
        boolean turretInRange = !bot.turret.isOutOfRange();
        if (!turretInRange) {
            shotInRange = false;
        }

        boolean canControlShooter = !bot.shooter.isShooting();
        if (canControlShooter) {
            boolean outtake = gamepad1.getButton(Button.LEFT_BUMPER)
                    || gamepad2.getTrigger(Trigger.RIGHT_TRIGGER) > 0.2;

            if (outtake) {
                bot.intake.outtake();
            } else if (gamepad1.getTrigger(Trigger.LEFT_TRIGGER) > 0.2
                    || gamepad2.getTrigger(Trigger.LEFT_TRIGGER) > 0.2) {
                bot.intake.intake();
            } else {
                bot.intake.stop();
            }

            if (gamepad1.wasJustPressed(Button.DPAD_DOWN)) {
                bot.intake.toggleGate();
            }
        }

        if (gamepad1.wasJustPressed(Button.DPAD_LEFT)) {
            bot.intake.toggleWxyz();
        }

        if (gamepad2.wasJustPressed(Button.LEFT_BUMPER)) {
            selectedShootSide = Side.LEFT;
        } else if (gamepad2.wasJustPressed(Button.RIGHT_BUMPER)) {
            selectedShootSide = Side.RIGHT;
        }

        if (gamepad2.wasJustPressed(Button.DPAD_RIGHT)) {
            shootAmount = 4;
        } else if (gamepad2.wasJustPressed(Button.DPAD_LEFT)) {
            shootAmount = 2;
        }

        if (autoShootEnabled) {
            gamepad1.gamepad.setLedColor(0, 255, 0, 100);
        } else {
            gamepad1.gamepad.setLedColor(255, 0, 0, 100);
        }

        if (gamepad2.wasJustPressed(Button.BACK)) {
            bot.intake.toggleGate();
        }

        botSettledDebouncer.periodic(
                Math.abs(bot.turret.getDistanceToGoalRate()) < maxAutoShootGoalRate,
                botSettledTime,
                0
        );

        boolean autoShoot = sotmEnabled
                && autoShootEnabled
                && !(gamepad1.getTrigger(Trigger.RIGHT_TRIGGER) > 0.5)
                && canControlShooter
                && hasBall
                && turretInRange
                && (shootAmount == 4 || !shotInRange)
                && botSettledDebouncer.getState()
                && (isSolo || (selectedShootSide == (pose.position.x < 0 ? Side.LEFT : Side.RIGHT)));

        if (autoShoot) {
            gamepad2.gamepad.setLedColor(0, 255, 0, 100);
        } else {
            gamepad2.gamepad.setLedColor(255, 0, 0, 100);
        }

        telemetry.addData("Auto shoot/Enabled", autoShootEnabled);
        telemetry.addData("Auto shoot/Side", selectedShootSide);
        telemetry.addData("Auto shoot/Can shoot", autoShoot);
        Side poseSide = pose.position.x < 0 ? Side.LEFT : Side.RIGHT;
        telemetry.addData("Auto shoot/Pose Side", poseSide);
        telemetry.addData("Auto shoot/Selected Side", selectedShootSide);
        telemetry.addData("Auto shoot/Side Matches", selectedShootSide == poseSide);

        if (operator.wasJustPressed(Button.X)) {
            scheduleShot(1);
        } else if (operator.wasJustPressed(Button.Y)) {
            scheduleShot(2);
        } else if (operator.wasJustPressed(Button.B)) {
            scheduleShot(3);
        } else if (operator.wasJustPressed(Button.A)) {
            scheduleShot(4);
        } else if (autoShoot) {
            scheduleShot(shootAmount);
        }

        if (canControlShooter) {
            boolean rightStick = isSolo ? gamepad1.wasJustPressed(Button.RIGHT_STICK_BUTTON)
                    : gamepad2.wasJustPressed(Button.RIGHT_STICK_BUTTON);

            if (rightStick) {
                bot.shooter.enable();
            }

            boolean leftStick = isSolo ? gamepad1.wasJustPressed(Button.LEFT_STICK_BUTTON)
                    : gamepad2.wasJustPressed(Button.LEFT_STICK_BUTTON);

            if (leftStick) {
                bot.shooter.disable();
            }
        }

        if (gamepad2.wasJustPressed(Button.DPAD_UP)) {
            Turret.manual = !Turret.manual;
        }

        if (Turret.manual) {
            Turret.manualPositionDegrees = 180 - 180 * gamepad2.getLeftX();
            autoShootEnabled = false;
        }

        if (gamepad1.wasJustPressed(Button.DPAD_UP)) {
            resetToCorner(true, pose.position.x < 0 ? Side.LEFT : Side.RIGHT);
        }

        if (gamepad1.wasJustPressed(Button.DPAD_RIGHT)) {
            resetToCorner(false, pose.position.x < 0 ? Side.LEFT : Side.RIGHT);
        }

        bot.drive.setDrivePowers(new PoseVelocity2d(
                new Vector2d(gamepad1.getLeftY(), -gamepad1.getLeftX()),
                driveCurve(-gamepad1.getRightX())));

        if (full) {
            gamepad1.gamepad.rumble(100);
        }

        if (turretInRange) {
            gamepad2.gamepad.rumble(100);
        }

        super.loop();
    }
}
