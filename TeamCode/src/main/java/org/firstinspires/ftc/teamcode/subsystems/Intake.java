package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.BooleanDebouncer;

@Config
public class Intake {
    public static double inPower = 1;
    public static double inTransferPower = 1;
    public static double outPower = -0.5;
    public static double midInPower = 0.5;
    public static double storePower = 0.1;

    public static double gateOpenPosition = 0.9300;
    public static double gateClosedPosition = 0.7700;

    public static double wxyzUpPosition = 0.75;
    public static double wxyzDownPosition = 0.050;

    public static double jamVelocity = 800;
    public static double jamTime = 200;
    public static double jamReversePower = -1;
    public static double jamReverseTime = 50;

    private final Telemetry telemetry;
    private final MotorEx bottomMotor;
    private final MotorEx topMotor;
    private final ServoEx gate;
    private final ServoEx wxyz;
    private final RampSensors rampSensors;
    private final BooleanDebouncer jamDebouncer = new BooleanDebouncer();
    private final ElapsedTime jamPauseTimer = new ElapsedTime();

    public enum State {
        INTAKE_FULL,
        INTAKE,
        STORE,
        OUTTAKE,
        STOP
    }

    private State state = State.STOP;
    private boolean pausingForJam = false;
    private double topVelocity;
    private double bottomVelocity;

    public boolean gateClosed = true;
    public boolean wxyzUp = true;

    public boolean antijamEnabled = false;

    public BooleanDebouncer intakeBrokenDebouncer = new BooleanDebouncer();
    public static double intakeBrokenTime = 3000;

    public Intake(Telemetry telemetry, MotorEx bottomMotor, MotorEx topMotor,
                  ServoEx gate, ServoEx wxyz, RampSensors rampSensors) {
        this.telemetry = telemetry;
        this.bottomMotor = bottomMotor;
        this.topMotor = topMotor;
        this.gate = gate;
        this.wxyz = wxyz;
        this.rampSensors = rampSensors;

        bottomMotor.setRunMode(Motor.RunMode.RawPower);
        topMotor.setRunMode(Motor.RunMode.RawPower);

        stop();
    }

    public void setPower(double power) {
        setPower(power, power);
    }

    private void setPower(double topPower, double bottomPower) {
        topMotor.set(topPower);
        bottomMotor.set(bottomPower);
    }

    public void setState(State state) {
        this.state = state;
    }

    public void intakeFull() {
        setState(State.INTAKE_FULL);
    }

    public void intake() {
        setState(State.INTAKE);
    }

    public void store() {
        setState(State.STORE);
    }

    public void outtake() {
        setState(State.OUTTAKE);
    }

    public void stop() {
        setState(State.STOP);
    }

    public void setGatePosition(double position) {
        gateClosed = Math.abs(gateClosedPosition - position) < 0.05;
        gate.set(position);
    }

    public void setWxyzPosition(double position) {
        wxyzUp = Math.abs(wxyzUpPosition - position) < 0.05;

        wxyz.set(position);
    }

    public boolean isGateClosed() {
        return gateClosed;
    }

    public void openGate() {
        setGatePosition(gateOpenPosition);
    }

    public void closeGate() {
        setGatePosition(gateClosedPosition);
    }

    public void upWxyz() {
        setWxyzPosition(wxyzUpPosition);
    }

    public void downWxyz() {
        setWxyzPosition(wxyzDownPosition);
    }

    public void enableAntijam() {
        antijamEnabled = true;
    }

    public void disableAntijam() {
        antijamEnabled = false;
    }

    public void toggleGate() {
        if (gateClosed) {
            openGate();
        } else {
            closeGate();
        }
    }

    public void toggleWxyz() {
        if (wxyzUp) {
            downWxyz();
        } else {
            upWxyz();
        }
    }

    public void periodic() {
        topVelocity = Math.abs(topMotor.getVelocity()) / topMotor.getCPR() * 60;
        bottomVelocity = Math.abs(bottomMotor.getVelocity()) / bottomMotor.getCPR() * 60;
        int pollenCount = rampSensors.getPollenCount();

        if (state == State.INTAKE) {
            boolean bottomIntaking = pollenCount < 4;

            intakeBrokenDebouncer.periodic(bottomIntaking && Math.abs(bottomVelocity) < 50, intakeBrokenTime, 0);

            if (intakeBrokenDebouncer.getState()) {
                antijamEnabled = false;
            }

            if (antijamEnabled && pausingForJam) {
                if (jamPauseTimer.milliseconds() < jamReverseTime) {
                    setPower(jamReversePower);
                    return;
                }

                pausingForJam = false;
                jamDebouncer.reset();
            } else {
                boolean bottomJammed = bottomIntaking && bottomVelocity < jamVelocity;
                jamDebouncer.periodic(bottomJammed, jamTime, 0);

                if (jamDebouncer.getState()) {
                    jamDebouncer.reset();
                    jamPauseTimer.reset();
                    pausingForJam = true;

                    return;
                }
            }
        }

        boolean isTopFull = pollenCount == 2;
        boolean isTopMoreThanFull = pollenCount > 2;
        boolean isBottomFull = pollenCount >= 4;

        switch (state) {
            case INTAKE_FULL:
                setPower(inPower, inTransferPower);
                break;
            case INTAKE:
                setPower(isTopFull ? midInPower :
                        isTopMoreThanFull ? storePower : inPower,
                        isBottomFull ? storePower : inTransferPower);
                break;
            case OUTTAKE:
                setPower(outPower);
                break;
            case STORE:
                setPower(storePower);
                break;
            case STOP:
                setPower(0);
                break;
        }
    }

    public void updateTelemetry() {
        telemetry.addData("Intake/Top velocity", topVelocity);
        telemetry.addData("Intake/Bottom velocity", bottomVelocity);
    }

    public State getState() {
        return state;
    }
}
