package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.BooleanDebouncer;

public class Intake {
    private final double inPower;
    private final double reducedPower;
    private final double outPower;
    private final double storePower;
    private final int fullThreshold;

    private final double gateOpenPosition;
    private final double gateClosedPosition;

    private final double jamVelocity;
    private final double jamTime;
    private final double jamReversePower;
    private final double jamReverseTime;
    private final double stallVelocity;
    private final double stallTime;

    private final Telemetry telemetry;
    private final String telemetryPrefix;
    private final MotorEx motor;
    private final ServoEx gate;
    private final RampSensors rampSensors;
    private final BooleanDebouncer jamDebouncer = new BooleanDebouncer();
    private final BooleanDebouncer stallDebouncer = new BooleanDebouncer();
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
    private double velocity;
    private boolean gateClosed = true;

    public boolean antijamEnabled = false;

    public Intake(Telemetry telemetry,
                  String telemetryPrefix,
                  MotorEx motor,
                  ServoEx gate,
                  RampSensors rampSensors,
                  double inPower,
                  double reducedPower,
                  double outPower,
                  double storePower,
                  int fullThreshold,
                  double gateOpenPosition,
                  double gateClosedPosition,
                  double jamVelocity,
                  double jamTime,
                  double jamReversePower,
                  double jamReverseTime,
                  double stallVelocity,
                  double stallTime) {
        this.telemetry = telemetry;
        this.telemetryPrefix = telemetryPrefix;
        this.motor = motor;
        this.gate = gate;
        this.rampSensors = rampSensors;
        this.inPower = inPower;
        this.reducedPower = reducedPower;
        this.outPower = outPower;
        this.storePower = storePower;
        this.fullThreshold = fullThreshold;
        this.gateOpenPosition = gateOpenPosition;
        this.gateClosedPosition = gateClosedPosition;
        this.jamVelocity = jamVelocity;
        this.jamTime = jamTime;
        this.jamReversePower = jamReversePower;
        this.jamReverseTime = jamReverseTime;
        this.stallVelocity = stallVelocity;
        this.stallTime = stallTime;

        motor.setRunMode(Motor.RunMode.RawPower);

        stop();
    }

    public void setPower(double power) {
        motor.set(power);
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

    public boolean isGateClosed() {
        return gateClosed;
    }

    public void openGate() {
        setGatePosition(gateOpenPosition);
    }

    public void closeGate() {
        setGatePosition(gateClosedPosition);
    }

    public void toggleGate() {
        if (gateClosed) {
            openGate();
        } else {
            closeGate();
        }
    }

    public void enableAntijam() {
        antijamEnabled = true;
    }

    public void disableAntijam() {
        antijamEnabled = false;
    }

    public void periodic() {
        velocity = Math.abs(motor.getVelocity()) / motor.getCPR() * 60;
        boolean rampFull = rampSensors.getPollenCount() >= fullThreshold;
        boolean collecting = state == State.INTAKE && !rampFull;

        stallDebouncer.periodic(collecting && velocity < stallVelocity, stallTime, 0);
        if (stallDebouncer.getState()) {
            disableAntijam();
        }

        if (collecting && antijamEnabled) {
            if (pausingForJam) {
                if (jamPauseTimer.milliseconds() < jamReverseTime) {
                    setPower(jamReversePower);
                    return;
                }

                pausingForJam = false;
                jamDebouncer.reset();
            } else {
                jamDebouncer.periodic(velocity < jamVelocity, jamTime, 0);

                if (jamDebouncer.getState()) {
                    jamDebouncer.reset();
                    jamPauseTimer.reset();
                    pausingForJam = true;

                    return;
                }
            }
        } else {
            pausingForJam = false;
            jamDebouncer.reset();
        }

        switch (state) {
            case INTAKE_FULL:
                setPower(inPower);
                break;
            case INTAKE:
                setPower(rampFull ? reducedPower : inPower);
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
        telemetry.addData(
                telemetryPrefix.isEmpty() ? "Intake/Velocity" : telemetryPrefix + "/Intake velocity",
                velocity);
    }

    public State getState() {
        return state;
    }
}
