package org.firstinspires.ftc.teamcode.subsystems;

import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.teamcode.subsystems.DashboardConfig.Tunable;

public class WXYZ {
    private final ServoEx servo;
    @Tunable private double upPosition;
    @Tunable private double downPosition;
    private boolean up = true;

    public WXYZ(ServoEx servo, double upPosition, double downPosition) {
        this.servo = servo;
        this.upPosition = upPosition;
        this.downPosition = downPosition;
    }

    public void setPosition(double position) {
        up = Math.abs(upPosition - position) < 0.05;
        servo.set(position);
    }

    public void up() {
        setPosition(upPosition);
    }

    public void down() {
        setPosition(downPosition);
    }

    public void toggle() {
        if (up) {
            down();
        } else {
            up();
        }
    }
}
