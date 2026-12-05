package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.roadrunner.Pose2d;

public class Poses {
    public static Pose2d start = new Pose2d(141.5 / 2 - (13.780 / 2 + 2.559), -23.097 + 13.710 / 2, Math.toRadians(0));
    public static Pose2d garden = new Pose2d(141.5 / 2 - (13.780 / 2 + 2.559) + 1, -141.5 / 2 + 13.710 / 2 - 1, Math.toRadians(0));
    public static Pose2d leftFlower = new Pose2d(-58, -24, Math.toRadians(180));
    public static Pose2d rightFlower = new Pose2d(24, -58, Math.toRadians(270));
    public static Pose2d park = new Pose2d(-36, -70, 0);
    public static Pose2d partnerIntake = new Pose2d(-24 + 2, -64, Math.toRadians(270));
    public static Pose2d shoot1 = new Pose2d(-50, -24, Math.toRadians(180));
    public static Pose2d shoot2 = new Pose2d(50, -24, Math.toRadians(0));
}
