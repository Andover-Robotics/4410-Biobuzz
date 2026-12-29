package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.variable.CustomVariable;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.auto.config.MecanumDrive;
import org.firstinspires.ftc.teamcode.auto.config.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.util.ColorUtils.Color;

import java.util.Arrays;

public class Bot {
    public enum Alliance {
        RED(Color.RED),
        BLUE(Color.BLUE);

        private final Color color;

        Alliance(Color color) {
            this.color = color;
        }

        public Color getColor() {
            return color;
        }
    }

    public static Alliance ALLIANCE = Alliance.RED;

    public final HardwareMap hardwareMap;

    public final Telemetry telemetry;

    public final MecanumDrive drive;
    public final Limelight limelight;
    public final VoltageSensor voltageSensor;
    public final ShootingGroup pollen;
    public final ShootingGroup nectar;
    public final WXYZ wxyz;
    public final Display display;

    public Bot(HardwareMap hardwareMap, Telemetry telemetry) {
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;

        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap);
        drive = new MecanumDrive(hardwareMap, localizer);
        limelight = new Limelight(hardwareMap.get(Limelight3A.class, "limelight"), localizer, telemetry);
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        Ramp pollenRamp = new Ramp(
                "Pollen",
                telemetry,
                hardwareMap.get(DigitalChannel.class, "pbb1"),
                hardwareMap.get(DigitalChannel.class, "pbb2"),
                hardwareMap.get(DigitalChannel.class, "pbb3"),
                hardwareMap.get(DigitalChannel.class, "pbb4"));

        Ramp nectarRamp = new Ramp(
                "Nectar",
                telemetry,
                hardwareMap.get(DigitalChannel.class, "nbb1"),
                hardwareMap.get(DigitalChannel.class, "nbb2"),
                hardwareMap.get(DigitalChannel.class, "nbb3"));

        MotorEx pollenIntakeMotor = new MotorEx(hardwareMap, "intake1", Motor.GoBILDA.RPM_1150);
        pollenIntakeMotor.setInverted(true);
        Intake pollenIntake = new Intake(
                "Pollen",
                telemetry,
                pollenIntakeMotor,
                new ServoEx(hardwareMap, "gate"),
                pollenRamp,
                nectarRamp,
                1,
                0.5,
                -0.5,
                0.1,
                4,
                0.93,
                0.77,
                800,
                200,
                -1,
                50,
                50,
                3000);

        Turret pollenTurret = new Turret(
                "Pollen",
                telemetry,
                new Vector2d(-12, -14),
                new Vector2d(12, -11.5),
                new Vector2d(-0.726, 0),
                -5,
                310,
                37,
                58,
                localizer,
                new ServoEx(hardwareMap, "turret1"),
                new ServoEx(hardwareMap, "pollenTurret2"),
                new double[]{0, 90},
                new double[]{0.03, 0.31},
                new InterpLUT()
                        .add(37, 0.75)
                        .add(58, 0.75)
                        .createLUT());

        Shooter pollenShooter = new Shooter(
                "Pollen",
                telemetry,
                new MotorEx(hardwareMap, "shooter1", Motor.GoBILDA.BARE),
                new MotorEx(hardwareMap, "shooter2", Motor.GoBILDA.BARE),
                voltageSensor,
                pollenIntake,
                pollenTurret,
                0.025,
                0,
                0,
                0.00255,
                0,
                100,
                250,
                250,
                new double[]{60, 120, 200, 400},
                new InterpLUT()
                        .add(37, 3050)
                        .add(40, 3070)
                        .add(43, 3070)
                        .add(46, 3070)
                        .add(49, 3125)
                        .add(52, 3150)
                        .add(55, 3165)
                        .add(58, 3170)
                        .createLUT());

        pollen = new ShootingGroup(pollenIntake, pollenShooter, pollenTurret,
                pollenRamp, localizer);

        MotorEx nectarIntakeMotor = new MotorEx(hardwareMap, "intake2", Motor.GoBILDA.RPM_1150);
        nectarIntakeMotor.setInverted(false);
        Intake nectarIntake = new Intake(
                "Nectar",
                telemetry,
                nectarIntakeMotor,
                new ServoEx(hardwareMap, "nectarGate"),
                nectarRamp,
                pollenRamp,
                1,
                0.5,
                -0.5,
                0.1,
                3,
                0.93,
                0.77,
                800,
                200,
                -1,
                50,
                50,
                3000);

        Turret nectarTurret = new Turret(
                "Nectar",
                telemetry,
                new Vector2d(-12, -12),
                new Vector2d(12, -13),
                new Vector2d(-0.726, 0),
                -5,
                310,
                37,
                58,
                localizer,
                new ServoEx(hardwareMap, "turret2"),
                new ServoEx(hardwareMap, "nectarTurret2"),
                new double[]{0, 90},
                new double[]{0.03, 0.315},
                new InterpLUT()
                        .add(37, 0.75)
                        .add(58, 0.75)
                        .createLUT());

        Shooter nectarShooter = new Shooter(
                "Nectar",
                telemetry,
                new MotorEx(hardwareMap, "nectarShooter1", Motor.GoBILDA.BARE),
                new MotorEx(hardwareMap, "nectarShooter2", Motor.GoBILDA.BARE),
                voltageSensor,
                nectarIntake,
                nectarTurret,
                0.025,
                0,
                0,
                0.00255,
                0,
                100,
                250,
                250,
                new double[]{60, 120, 200, 400},
                new InterpLUT()
                        .add(37, 3050)
                        .add(40, 3070)
                        .add(43, 3070)
                        .add(46, 3070)
                        .add(49, 3125)
                        .add(52, 3150)
                        .add(55, 3165)
                        .add(58, 3170)
                        .createLUT());

        nectar = new ShootingGroup(nectarIntake, nectarShooter, nectarTurret,
                nectarRamp, localizer);

        wxyz = new WXYZ(new ServoEx(hardwareMap, "wxyz"));

        display = new Display(Arrays.asList(
                new ServoEx(hardwareMap, "d1"),
                new ServoEx(hardwareMap, "d2"),
                new ServoEx(hardwareMap, "d3"),
                new ServoEx(hardwareMap, "d4")),
                nectarRamp, pollenRamp, nectarTurret, pollenTurret);
    }

    public CustomVariable dashboardConfig(DashboardConfig dashboard) {
        CustomVariable config = new CustomVariable();
        config.putVariable("Pollen", pollen.dashboardConfig(dashboard));
        config.putVariable("Nectar", nectar.dashboardConfig(dashboard));
        return config;
    }

    public void init() {
        limelight.start();
    }

    public void periodic() {
        drive.updatePoseEstimate();

        pollen.ramp.periodic();
        nectar.ramp.periodic();

        pollen.periodic();
        nectar.periodic();
        display.periodic();

        updateTelemetry();
        telemetry.update();
    }

    public Action actionPeriodic() {
        return packet -> {
            periodic();
            return true;
        };
    }

    public void stop() {
        limelight.stop();
        stop(pollen);
        stop(nectar);

        display.clear();
    }

    private void stop(ShootingGroup group) {
        group.shooter.disable();
        group.shooter.periodic();
        group.intake.closeGate();
        group.intake.stop();
        group.intake.periodic();
    }

    public void updateTelemetry() {
        Pose2d pose = drive.localizer.getPose();
        telemetry.addData("Bot/X", pose.position.x);
        telemetry.addData("Bot/Y", pose.position.y);
        telemetry.addData("Bot/Heading", Math.toDegrees(pose.heading.toDouble()));
        limelight.updateTelemetry();

        pollen.updateTelemetry();
        nectar.updateTelemetry();
    }
}
