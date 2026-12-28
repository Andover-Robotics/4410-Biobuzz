package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

@Config
public class WXYZ {
    public static volatile double UP_POSITION = 0.75;
    public static volatile double DOWN_POSITION = 0.05;

    private final ServoEx servo;
    private boolean up = true;

    public WXYZ(ServoEx servo) {
        this.servo = servo;
    }

    public void setPosition(double position) {
        up = Math.abs(UP_POSITION - position) < 0.05;
        servo.set(position);
    }

    public void up() {
        setPosition(UP_POSITION);
    }

    public void down() {
        setPosition(DOWN_POSITION);
    }

    public void toggle() {
        if (up) {
            down();
        } else {
            up();
        }
    }
}
