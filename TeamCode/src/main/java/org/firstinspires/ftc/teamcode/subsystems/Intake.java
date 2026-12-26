package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.BooleanDebouncer;
import org.firstinspires.ftc.teamcode.subsystems.DashboardConfig.Tunable;

public class Intake {
    private static final int totalBotCapacity = 4;

    @Tunable private double inPower;
    @Tunable private double reducedPower;
    @Tunable private double outPower;
    @Tunable private double storePower;
    @Tunable private int fullThreshold;

    @Tunable private double gateOpenPosition;
    @Tunable private double gateClosedPosition;

    @Tunable private double jamVelocity;
    @Tunable private double jamTime;
    @Tunable private double jamReversePower;
    @Tunable private double jamReverseTime;
    @Tunable private double stallVelocity;
    @Tunable private double stallTime;

    private final Telemetry telemetry;
    private final String telemetryPrefix;
    private final MotorEx motor;
    private final ServoEx gate;
    private final RampSensors primaryRampSensors;
    private final RampSensors secondaryRampSensors;
    private final BooleanDebouncer jamDebouncer = new BooleanDebouncer();
    private final BooleanDebouncer disconnectedDebouncer = new BooleanDebouncer();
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

    public Intake(String telemetryPrefix,
                  Telemetry telemetry,
                  MotorEx motor,
                  ServoEx gate,
                  RampSensors primaryRampSensors,
                  RampSensors secondaryRampSensors,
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
        this.telemetryPrefix = telemetryPrefix;
        this.telemetry = telemetry;
        this.motor = motor;
        this.gate = gate;
        this.primaryRampSensors = primaryRampSensors;
        this.secondaryRampSensors = secondaryRampSensors;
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

        int totalRampCount = primaryRampSensors.getCount() + secondaryRampSensors.getCount();

        boolean atCapacity = totalRampCount >= totalBotCapacity;
        boolean rampFull = primaryRampSensors.getCount() >= fullThreshold;
        boolean collecting = state == State.INTAKE && !atCapacity && !rampFull;

        disconnectedDebouncer.periodic(collecting && velocity < stallVelocity, stallTime, 0);
        if (disconnectedDebouncer.getState()) {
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
                setPower(atCapacity || rampFull ? reducedPower : inPower);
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
