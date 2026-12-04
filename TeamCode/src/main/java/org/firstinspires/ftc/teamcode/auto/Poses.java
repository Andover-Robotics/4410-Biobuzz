package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.roadrunner.Pose2d;

public class Poses {
    public static Pose2d startPose = new Pose2d(141.5 / 2 - 13.710 / 2, -23.097 + 13.780 / 2, Math.toRadians(270));
    public static Pose2d gardenPose = new Pose2d(141.5 / 2 - (13.780 / 2 + 2.559), -141.5 / 2 + 13.710 / 2 +1, Math.toRadians(0));
    public static Pose2d leftFlower = new Pose2d(-58, -24, Math.toRadians(180));
    public static Pose2d rightFlower = new Pose2d(24, -56, Math.toRadians(270));
    public static Pose2d park = new Pose2d(-18, -60, 0);
    public static Pose2d partnerIntake = new Pose2d(-26, -56, Math.toRadians(-10));
    public static Pose2d shootPose1 = new Pose2d(-50, -24, Math.toRadians(180));
    public static Pose2d shootPose2 = new Pose2d(50, -24, Math.toRadians(0));
}
