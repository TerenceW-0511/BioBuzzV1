package org.firstinspires.ftc.teamcode.pedro.teleop.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.teleop.Values;

public class Turret {
    public double filteredX = 0.0;
    private double lastFrameTs = -1.0;

    public static final double GEAR_RATIO = 24.0 / 40.0 * 79/47;

    public static final double SERVO_CENTER = 0.5;
    public static final double SERVO_RANGE_DEGREES = 320.0;
    public static final double MIN_SERVO_POS = 0.08;
    public static final double MAX_SERVO_POS = 0.92;

    public static final double MAX_TURRET_DEG = 240.0;
    public static final double MIN_TURRET_DEG = -240.0;

    public static double ANTIBACKLASH = 0.015;

    private static final double TX_CAPTURE = 25.0;
    private static final double TX_DEADBAND = 0.5;
    private static final double TRIM_CLAMP = 15.0;

    public double currentOffsetDeg = 0.0;
    public static double test = -0.45;

    public static double ticksToDegrees(double deg) {
        return deg;
    }

    public static double degreesToTicks(double degrees) {
        return degrees;
    }

    public static double Distance(double botX, double botY, double goalX, double goalY) {
        return Math.hypot(botX - goalX, botY - goalY);
    }

    public double Autoaim(double robotX, double robotY, double headingRad, double goalX, double goalY, Limelight3A ll, double unusedParam) {
        double relRad = Math.atan2(goalY - robotY, goalX - robotX) - headingRad;
        relRad = Math.atan2(Math.sin(relRad), Math.cos(relRad));

        double baseTargetDeg = Math.toDegrees(relRad) + currentOffsetDeg;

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

        double totalDeg = baseTargetDeg + filteredX + Values.turretOverride;
        return Range.clip(totalDeg, MIN_TURRET_DEG, MAX_TURRET_DEG);
    }
    public double Turret_PID(Hardware hardware, double targetDeg) {
        targetDeg = Range.clip(targetDeg, MIN_TURRET_DEG, MAX_TURRET_DEG);

        double servoDegNeeded = targetDeg * GEAR_RATIO;

        double calculatedServoPos = SERVO_CENTER + (servoDegNeeded / SERVO_RANGE_DEGREES);

        double clippedPos = Range.clip(calculatedServoPos, MIN_SERVO_POS, MAX_SERVO_POS);

        hardware.turret1.setPosition(Range.clip(clippedPos, 0.0, 1.0));
        hardware.turret2.setPosition(Range.clip(clippedPos, 0.0, 1.0));

        return clippedPos;
    }
}