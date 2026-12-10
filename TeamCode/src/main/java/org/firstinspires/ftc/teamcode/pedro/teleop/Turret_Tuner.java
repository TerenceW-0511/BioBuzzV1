package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDController;

@Config
@TeleOp(name = "TurretTuner", group = "Tuning")
public class Turret_Tuner extends OpMode {

    public static double targetposition = 0;

    public static double tp = 0.0;
    public static double ti = 0.0;
    public static double td = 0.00;
    public static double ks = 0.0;
    public static double izone = 250;

    public static double angle = 0;
    public static double angle1 = 0;

    public static double pos = 0;
    public static double tolerance = 5;
    public static double limit = 0;

    private Servo turret1, turret2, flower, limiter, hood;
    private DcMotorEx turret;
    private FtcDashboard dashboard = FtcDashboard.getInstance();

    PIDController pid = new PIDController(0, 0, 0);

    @Override
    public void init() {
        turret1 = hardwareMap.get(Servo.class, "Turret1");
        turret2 = hardwareMap.get(Servo.class, "Turret2");
        turret = hardwareMap.get(DcMotorEx.class, "Turret");
        flower = hardwareMap.get(Servo.class, "IntakeR");
        limiter = hardwareMap.get(Servo.class, "Limiter");
        hood = hardwareMap.get(Servo.class, "Hood");

        flower.setPosition(Values.flowerRampOff);

        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        pid = new PIDController(tp, ti, td);
    }

    @Override
    public void loop() {
//        double target = targetposition;
//        double currentPos = turret.getCurrentPosition();
//        double error = target - currentPos;
//        limiter.setPosition(pos);
//        flower.setPosition(Values.flowerRampOff);
//        if (Math.abs(error) > izone || Math.abs(error) <= tolerance) {
//            pid.reset();
//        }
//
//        pid.setPID(tp, ti, td);
//
//        double power;
//        if (Math.abs(error) <= tolerance) {
//            power = 0;
//        } else {
//            double rawPid = -pid.calculate(currentPos, target);
//            power = rawPid + Math.copySign(ks, rawPid);
//        }
//
//        double clipped = Range.clip(power, -1.0, 1.0);
//        double servoPos1 = (clipped + 1.0) / 2.0;
//        double servoPos2 = servoPos1;

        turret1.setPosition(pos);
        turret2.setPosition(pos);

        // Telemetry
        TelemetryPacket packet = new TelemetryPacket();
//        packet.put("Target", target);
        packet.put("Current", turret1.getPosition());
        packet.put("curretn2", turret2.getPosition());
//        packet.put("Current", currentPos);
//        packet.put("Error", error);
//        packet.put("Power", clipped);
//        packet.put("Servo 1", servoPos1);
//        packet.put("Servo 2", servoPos2);
        dashboard.sendTelemetryPacket(packet);

//        telemetry.addData("Target", target);
//        telemetry.addData("Current", currentPos);
//        telemetry.addData("Error", error);
//        telemetry.addData("Power", clipped);
        telemetry.update();
    }
}