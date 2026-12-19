package org.firstinspires.ftc.teamcode.auto;

import com.acmerobotics.roadrunner.Pose2d;

public class Poses {
    // width: 13.710, height: 13.780

    // SOLO AUTO
    public static Pose2d start = new Pose2d(141.5 / 2 - (13.780 / 2 + 2.559), -23.097 + 13.710 / 2, Math.toRadians(0));
    public static Pose2d garden = new Pose2d(141.5 / 2 - (13.780 / 2 + 2.559), -141.5 / 2 + 13.710 / 2 + 1, Math.toRadians(-5));
    public static Pose2d leftFlower = new Pose2d(-58, -24, Math.toRadians(180));
    public static Pose2d rightFlower = new Pose2d(23, -56, Math.toRadians(270));
    public static Pose2d park = new Pose2d(-25, -60, Math.toRadians(0));
    public static Pose2d partnerIntake = new Pose2d(-141.5 / 2 + 13.710 / 2, -141.5 / 2 + (13.780 / 2 + 2.559) - 1, Math.toRadians(270));
    public static Pose2d shoot1 = new Pose2d(start.position.x - 7, start.position.y, start.heading.log());
    public static Pose2d shoot2 = new Pose2d(-52, -24, Math.toRadians(180));
    public static Pose2d shoot3 = new Pose2d(leftFlower.position.x + 5, leftFlower.position.y, leftFlower.heading.log());
    public static Pose2d shoot4 = new Pose2d(52, -20, Math.toRadians(270));
    public static Pose2d shoot5 = new Pose2d(52, -20, Math.toRadians(0));

    // PARK AUTO
    public static Pose2d leftStartingPose = new Pose2d(-141.5 / 2 + (13.780 / 2 + 2.559), -141.5 / 2 + 13.710 / 2, Math.toRadians(180));
    public static Pose2d rightStartingPose = new Pose2d(-7, -65, Math.toRadians(180));
}
