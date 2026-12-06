package org.firstinspires.ftc.teamcode.pedro.teleop.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PDController;
import com.seattlesolvers.solverslib.controller.PIDController;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.pedro.teleop.Values;

public class Turret {
    double currentOffset = 0;
    double LEFT_OFFSET = 3.0;
    double RIGHT_OFFSET = -3.0;
    public static double test = -0.45;//-2.3
    public static double izone = 250;
    private static final double TX_DEADBAND = 0.6; // might have to cahnge #2
    private static final double TX_CAPTURE  = 12.0; // 12
    private static final double TRIM_CLAMP  = 600; // might have to change to 600
    public double filteredX = 0;

    public double currentOffsetDeg;

    public static final double TICKS_PER_DEGREE = 6834.0 / 180.0; // ~37.9667 ticks/deg
    public static final double HALF_TURRET_RANGE_TICKS = 6834.0;  // 180 degrees in ticks
    public static final double FULL_TURRET_RANGE_TICKS = 13668.0;
    public static final double TICKS_PER_RADIAN = 6834.0 / Math.PI; // ~2175.33 ticks/rad

    public static final double MAX_TURRET_TICKS = 5500;
    public static final double MIN_TURRET_TICKS = -5500;
    public static double Tolerance = 5;

    public static double tP = 0.000365;
    public static double tS = 0.055;
    private double lastFrameTs = -1;

    public static double tI = 0.00001;

//0.0000025 0.0000071
    public static double tD = 0.000006;


    public static double ticksToDegrees(double ticks) {
        return ticks / TICKS_PER_DEGREE;
    }
    public static double toInches(double meters){
        return meters*39.3701;
    }
//    public static Pose fromPose3d(Pose3D original) {
//        Pose pose = new Pose(
//                toInches(original.getPosition().y) + 72,
//                -toInches(original.getPosition().x) + 72,
//                original.getOrientation().getYaw(AngleUnit.RADIANS) + Math.PI / 2
//        );
//        return pose.heading((pose.heading() + Math.PI) % (2 * Math.PI));
//    }
    public static double degreesToTicks(double degrees) {
        return degrees * TICKS_PER_DEGREE;
    }

    private final PIDController pid = new PIDController(tP, tI, tD);
////
//
//    public double Autoaim(double robotX, double robotY, double heading, double goalx, double goaly) {
//        double dx = goalx - robotX;
//        double dy = goaly - robotY;
//        double angleToTarget = Math.atan2(dy, dx);
//        double relativeAngle = angleToTarget - heading;
////        LLResult result= ll.getLatestResult();
////        Values.txRaw = result.getTx();
////        Values.tx = result.getTx();
//        relativeAngle = Math.atan2(Math.sin(relativeAngle), Math.cos(relativeAngle));
//        return relativeAngle * TICKS_PER_RADIAN;
//    }
public double Autoaim(double robotX, double robotY, double heading, double goalx, double goaly, Limelight3A ll, double currentTicks) {
    double rel = Math.atan2(goaly - robotY, goalx - robotX) - heading;
    rel = Math.atan2(Math.sin(rel), Math.cos(rel));
    if (Values.team == Values.Team.RED) {
        if (robotX > 60); {
            LEFT_OFFSET = 3;
            RIGHT_OFFSET = -6;
        }
        currentOffsetDeg = (robotY > 70.0) ? LEFT_OFFSET : RIGHT_OFFSET;// 1 =37.97 ticks
    } else {
        if (robotX > 100); {
            LEFT_OFFSET = 5;
            RIGHT_OFFSET = -0;
        }
        currentOffsetDeg = (robotY > 70.0) ? 3.0 : -3.0;
    }
    double offsetTicks = currentOffsetDeg * TICKS_PER_DEGREE;
//    double offsetTicks = TICKS_PER_DEGREE;
    double baseTargetTicks = rel * TICKS_PER_RADIAN + offsetTicks;

    if (ll != null) {
        LLResult r = ll.getLatestResult();
        boolean fresh = ll.getTimeSinceLastUpdate() < 150;
        if (r != null && r.isValid() && fresh) {
            double ts = r.getTimestamp();
            if (ts != lastFrameTs) {
                lastFrameTs = ts;
                double tx = r.getTx();
                Values.txRaw = tx;
                if (Math.abs(tx) < TX_CAPTURE && Math.abs(tx) > TX_DEADBAND) {
                    filteredX = Range.clip(filteredX + test * tx, -TRIM_CLAMP, TRIM_CLAMP);
                }
            }
        } else {
            filteredX *= 0.99;
        }
    }
    return Range.clip(baseTargetTicks + filteredX + Values.turretOverride,
            MIN_TURRET_TICKS, MAX_TURRET_TICKS);
}

//public double Autoaim(double robotX, double robotY, double heading,
//                      double goalx, double goaly, Limelight3A ll) {
//    double rel = Math.atan2(goaly - robotY, goalx - robotX) - heading;
//    rel = Math.atan2(Math.sin(rel), Math.cos(rel));
//    double baseTargetTicks = rel * TICKS_PER_RADIAN;
//
//    if (ll != null) {
//        LLResult r = ll.getLatestResult();
//        boolean fresh = ll.getTimeSinceLastUpdate() < 150;
//        if (r != null && r.isValid() && fresh) {
//            double tx = r.getTx();
//            Values.txRaw = tx;
//            if (Math.abs(tx) < TX_CAPTURE && Math.abs(tx) > TX_DEADBAND) {
//                filteredX = Range.clip(filteredX + test * tx, -TRIM_CLAMP, TRIM_CLAMP);
//            }
//        } else {
//            filteredX *= 0.99;
//        }
//    }
//    return Range.clip(baseTargetTicks + filteredX + Values.turretOverride,
//            MIN_TURRET_TICKS, MAX_TURRET_TICKS);
//}



    public static double Distance(double botX, double botY, double goalX, double goalY) {
        double dx = botX - goalX;
        double dy = botY - goalY;
        double distance = Math.hypot(dx, dy);
        return distance;
    }

    public double Turret_PID(Hardware hardware, double targetTicks) {
        double current = hardware.turret.getCurrentPosition();
        targetTicks = Range.clip(targetTicks, MIN_TURRET_TICKS, MAX_TURRET_TICKS);
        double error = targetTicks - current;

        if (Math.abs(error) > izone || Math.abs(error) <= Tolerance) {
            pid.reset();
        }

        pid.setPID(tP, tI, tD);

        double power;
        if (Math.abs(error) <= Tolerance) {
            power = 0;
        } else {
            double rawPid = pid.calculate(current, targetTicks);
            power = rawPid + Math.copySign(tS, error);
        }

        double clipped = Range.clip(power, -1.0, 1.0);
        double servoPos = (clipped + 1.0) / 2.0;

        hardware.turret1.setPosition(servoPos);
        hardware.turret2.setPosition(servoPos);
        return clipped;
    }
//    public void manualRelocalize(Follower follower){
//        double y = follower.getPose().getY();
//        if (Values.team==Values.Team.BLUE) {
//            if (y>50){
//                follower.setPose(new Pose(16.2,77.5,Math.toRadians(180)));
//            }else {
//                follower.setPose(new Pose(135 - 23.5, 6.5, Math.toRadians(0)));
//            }
//        }else{
//            if (y>50){
//                follower.setPose(new Pose(128,77.5,Math.toRadians(0)));
//            }else {
//                follower.setPose(new Pose(9+23.5,6.5,Math.toRadians(180)));
//            }
//
//        }
//        filteredX=0;
//        Values.turretOverride=0;
//        Values.tx=0;
//        Values.llOverride=0;
//    }
}
