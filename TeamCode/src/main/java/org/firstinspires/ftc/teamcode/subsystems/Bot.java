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
import org.firstinspires.ftc.teamcode.subsystems.sensors.Limelight;

public class Bot {
    public final HardwareMap hardwareMap;

    public final Telemetry telemetry;

    public final MecanumDrive drive;
    public final VoltageSensor voltageSensor;
    public final ShootingGroup pollen;
    public final ShootingGroup nectar;
    public final WXYZ wxyz;
    public Limelight limelight = null;

    public Bot(HardwareMap hardwareMap, Telemetry telemetry) {
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;

        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap);
        drive = new MecanumDrive(hardwareMap, localizer);
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        RampSensors pollenRampSensors = new RampSensors(
                "Pollen",
                telemetry,
                20,
                50,
                hardwareMap.get(DigitalChannel.class, "rampBB4"),
                hardwareMap.get(DigitalChannel.class, "rampBB3"),
                hardwareMap.get(DigitalChannel.class, "rampBB2"),
                hardwareMap.get(DigitalChannel.class, "rampBB1"));

        RampSensors nectarRampSensors = new RampSensors(
                "Nectar",
                telemetry,
                20,
                50,
                hardwareMap.get(DigitalChannel.class, "nectarRampBB1"),
                hardwareMap.get(DigitalChannel.class, "nectarRampBB2"),
                hardwareMap.get(DigitalChannel.class, "nectarRampBB3"));

        MotorEx pollenIntakeMotor = new MotorEx(hardwareMap, "intake1", Motor.GoBILDA.RPM_1150);
        pollenIntakeMotor.setInverted(true);
        Intake pollenIntake = new Intake(
                "Pollen",
                telemetry,
                pollenIntakeMotor,
                new ServoEx(hardwareMap, "gate"),
                pollenRampSensors,
                nectarRampSensors,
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
                new double[] {0, 90},
                new double[] {0.03, 0.31},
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
                new double[] {60, 120, 200, 400},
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

        pollen = new ShootingGroup("Pollen", pollenIntake, pollenShooter, pollenTurret,
                pollenRampSensors, localizer);

        MotorEx nectarIntakeMotor = new MotorEx(hardwareMap, "intake2", Motor.GoBILDA.RPM_1150);
        nectarIntakeMotor.setInverted(false);
        Intake nectarIntake = new Intake(
                "Nectar",
                telemetry,
                nectarIntakeMotor,
                new ServoEx(hardwareMap, "nectarGate"),
                nectarRampSensors,
                pollenRampSensors,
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
                new double[] {0, 90},
                new double[] {0.03, 0.315},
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
                new double[] {60, 120, 200, 400},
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

        nectar = new ShootingGroup("Nectar", nectarIntake, nectarShooter, nectarTurret,
                nectarRampSensors, localizer);

        wxyz = new WXYZ(new ServoEx(hardwareMap, "wxyz"), 0.75, 0.05);
    }

    public CustomVariable dashboardConfig(DashboardConfig dashboard) {
        CustomVariable config = new CustomVariable();
        config.putVariable(pollen.name, pollen.dashboardConfig(dashboard));
        config.putVariable(nectar.name, nectar.dashboardConfig(dashboard));
        config.putVariable("WXYZ", dashboard.from(wxyz));
        return config;
    }

    public void init() {
    }

    public void initLimelight() {
        limelight = new Limelight(
                telemetry,
                hardwareMap.get(Limelight3A.class,"limelight"),
                pollen.turret);
    }

    public void periodic() {
        drive.updatePoseEstimate();

        pollen.rampSensors.periodic();
        nectar.rampSensors.periodic();

        pollen.periodic();
        nectar.periodic();

        if (limelight != null) {
            limelight.periodic();
        }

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
        stop(pollen);
        stop(nectar);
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

        pollen.updateTelemetry();
        nectar.updateTelemetry();
        if (limelight != null) {
            limelight.updateTelemetry();
        }
    }
}
