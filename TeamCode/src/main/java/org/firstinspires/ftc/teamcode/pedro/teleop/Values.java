package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.pedropathing.math.Pose;

import java.lang.reflect.Array;

public class Values {
    /// 360 = 13,668.13;57.72, 56.13
    public static boolean farGoal = false;

    public static double BOTLENGTH = 16.2992;

    public static double BOTWIDTH = 12.4409;
    public static double offsetAngle=0,txRaw=0,tx = 0,lastTxRaw=0, llOffset = 0;
    public static boolean txStale = false;
    public static double turretOverride=0;
    public static double flowerRampOff = 0.9; ///range is 0.8 0.9 and 1.0
    public static double flowerRampOn = 0.03;
//    public static double angle = 0.025;
    public static Pose robotPose = null;

    public static Pose[] presetPoses = {
            new Pose(BOTWIDTH / 2.0, 144.0 - (BOTLENGTH / 2.0), Math.toRadians(270)), /// Red_corner
            new Pose(144.0 - (BOTWIDTH / 2.0), BOTLENGTH / 2.0, Math.toRadians(90))   /// Blue_corner
    };
    public static String[] poseNames= {"Red_corner", "blue_corner"};
    public static String currentlocal;
    public static int currentPoseIndex = 0;

    public static boolean lastRight = false;
    public static boolean lastLeft = false;
    public static double filteredX = 0;

    public static double goalX = 0, goalY = 0;
    public static final double FAR_ON = 74.0, FAR_OFF = 66.0;
    public static Modes mode = Modes.INTAKING;
    public static Team team = Team.RED;

    public static Flower flower = Flower.FLOWER_OFF;
    public static boolean init = true,rumble=false;

    public static final double Turretpos = 0;
    public static final double HOOD_MAX = 0.5, HOOD_MIN = 0.1;

    public static final double LIMITER_OPEN = 0.9, LIMITER_CLOSED = 0.4;
    public enum Flower{
        FLOWER_ON,
        FLOWER_OFF
    }

    public enum Modes {
        INTAKING,
        SHOOTING
    }

    public enum Team {
        RED,
        BLUE
    }

}

