package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.teamcode.auto.config.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.sensors.Limelight;

import java.util.List;

@Config
public class Bot {
    public final HardwareMap hardwareMap;

    public final Telemetry telemetry;

    public final MecanumDrive drive;
    public final VoltageSensor voltageSensor;
    public final Display display;
    public final Intake intake;
    public final RampSensors rampSensors;
    public final Turret turret;
    public final Shooter shooter;
    public Limelight limelight;

    public Bot(HardwareMap hardwareMap, Telemetry telemetry) {
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;

        rampSensors = new RampSensors(
                telemetry,
                hardwareMap.get(DigitalChannel.class, "rampBB4"),
                hardwareMap.get(DigitalChannel.class, "rampBB3"),
                hardwareMap.get(DigitalChannel.class, "rampBB2"),
                hardwareMap.get(DigitalChannel.class, "rampBB1"));

        MotorEx intakeMotor1 = new MotorEx(hardwareMap, "intake1", Motor.GoBILDA.RPM_1150);
        MotorEx intakeMotor2 = new MotorEx(hardwareMap, "intake2", Motor.GoBILDA.RPM_1150);
        intakeMotor1.setInverted(true);
        intake = new Intake(
                telemetry,
                intakeMotor1, intakeMotor2,
                new ServoEx(hardwareMap, "gate"),
                new ServoEx(hardwareMap, "wxyz"),
                rampSensors);

        drive = new MecanumDrive(hardwareMap);

        turret = new Turret(telemetry, drive.localizer,
                new ServoEx(hardwareMap, "turret1"),
                new ServoEx(hardwareMap, "turret2"));

        display = new Display(telemetry, List.of(
                new ServoEx(hardwareMap, "display1"),
                new ServoEx(hardwareMap, "display2"),
                new ServoEx(hardwareMap, "display3"),
                new ServoEx(hardwareMap, "display4")),
                turret, rampSensors);

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        shooter = new Shooter(
                telemetry,
                new MotorEx(hardwareMap, "shooter1", Motor.GoBILDA.BARE),
                new MotorEx(hardwareMap, "shooter2", Motor.GoBILDA.BARE),
                voltageSensor,
                intake,
                turret);
        limelight = new Limelight(telemetry, hardwareMap.get(Limelight3A.class,"limelight"), turret);
        limelight.initLimelight();
    }

    public void init() {
    }

//    public void initLimelight() {
//        limelight = new Limelight(telemetry, hardwareMap.get(Limelight3A.class, "limelight"), turret);
//    }

    public void periodic() {
        PoseVelocity2d robotVelocity = drive.updatePoseEstimate();

        turret.periodic(robotVelocity);

        if (limelight != null) {
            limelight.periodic();
        }

        rampSensors.periodic();
        intake.periodic();
        shooter.periodic();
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
        shooter.disable();
        shooter.periodic();
        intake.closeGate();
        intake.stop();
        intake.periodic();
    }

    public void updateTelemetry() {
        Pose2d pose = drive.localizer.getPose();
        telemetry.addData("Bot/X", pose.position.x);
        telemetry.addData("Bot/Y", pose.position.y);
        telemetry.addData("Bot/Heading", Math.toDegrees(pose.heading.toDouble()));

        intake.updateTelemetry();
        rampSensors.updateTelemetry();
        display.updateTelemetry();
        turret.updateTelemetry();
        shooter.updateTelemetry();
        if (limelight != null) {
            limelight.updateTelemetry();
        }
    }
}
