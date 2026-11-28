package org.firstinspires.ftc.teamcode.pedro.teleop;
import android.animation.ValueAnimator;
import android.widget.Switch;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.util.Timing;

import java.util.List;
import java.util.concurrent.TimeUnit;
import com.qualcomm.hardware.lynx.LynxModule;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.teleop.subsystems.Hardware;
import org.firstinspires.ftc.teamcode.pedro.teleop.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.subsystems.Turret;

@TeleOp(name = "Teleop-biobust", group = "Teleop")
public class Teleop extends OpMode {
    public Hardware hardware;
    private Shooter flywheel;
    double target_zero = 0;
    private Shooter shooter;
    private Timing.Stopwatch stopwatch;

    private Timing.Stopwatch Team_stopwatch;

    private Follower robot;
    private Turret turret;
    private boolean hasSwitched = false;

    List<LynxModule> allHubs;

    @Override
    public void init() {

        hardware = new Hardware(hardwareMap, false);
        shooter = new Shooter();
        flywheel = new Shooter();
        turret = new Turret();
        robot = Constants.create(hardwareMap);
        stopwatch = new Timing.Stopwatch(TimeUnit.MILLISECONDS);
        Team_stopwatch = new Timing.Stopwatch(TimeUnit.MILLISECONDS);
        hardware.hood.setPosition(Values.HOOD_MAX);

        hardware.turret1.setPosition(0.5);
        hardware.turret2.setPosition(0.5);
        telemetry.update();

        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        if (Values.robotPose != null) {
            robot.setPose(Values.robotPose);
        } else {
            robot.setPose(Values.presetPoses[Values.currentPoseIndex]);
        }
        robot.update();
        hardware.sintake.setPosition(1);
        Values.farGoal = false;
        Values.mode = Values.Modes.INTAKING;
    }

    @Override
    public void init_loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
            if (gamepad1.dpad_right && !Values.lastRight) {
                Values.currentPoseIndex = Range.clip(Values.currentPoseIndex + 1, 0, Values.presetPoses.length - 1);
            }
            if (gamepad1.dpad_left && !Values.lastLeft) {
                Values.currentPoseIndex = Range.clip(Values.currentPoseIndex - 1, 0, Values.presetPoses.length - 1);
            }
            Values.lastRight = gamepad1.dpad_right;
            Values.lastLeft = gamepad1.dpad_left;
            if (gamepad1.leftBumperWasPressed()) {
                Values.team = Values.Team.BLUE;
            } else if (gamepad1.rightBumperWasPressed()) {
                Values.team = Values.Team.RED;
            }
            if (gamepad1.triangle) {
                hardware.turret.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
                hardware.turret.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            }
        telemetry.addData("team :", Values.team);
        telemetry.addData("pose", Values.robotPose != null ? "FROM AUTO" : "fallback", robot.pose().x(), robot.pose().y(), Math.toDegrees(robot.pose().heading()));
        telemetry.addData("turret", "%.1f deg  (TRIANGLE = zero it, only if it points straight forward)", Turret.ticksToDegrees(hardware.turret.getCurrentPosition()));
        telemetry.addData("Start Pose", Values.poseNames[Values.currentPoseIndex] + " (" + Values.presetPoses[Values.currentPoseIndex] + ")");
        telemetry.update();

    }
    @Override
    public void start() {
        Values.robotPose = null;
        robot.manual();
        stopwatch.start();

        hardware.pp.update();
        hardware.ll.start();
        hardware.ll.pipelineSwitch(Values.team == Values.Team.RED ? 1 : 2);
    }


    @Override
    public void loop() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        boolean leftBumperPressed = gamepad1.leftBumperWasPressed();
        boolean rightBumperPressed = gamepad1.rightBumperWasPressed();
        boolean squarePressed = gamepad1.squareWasPressed();

        if (squarePressed && Values.flower != Values.Flower.FLOWER_ON ){
            hardware.sintake.setPosition(Values.angle);
            Values.flower = Values.Flower.FLOWER_ON;
        } else if (squarePressed && Values.flower != Values.Flower.FLOWER_OFF){
            hardware.sintake.setPosition(0.98);
            Values.flower = Values.Flower.FLOWER_OFF;
        }
        robot.update();
        double botx = robot.pose().x();
        double boty = robot.pose().y();
        double botheading = robot.pose().heading();
        hardware.pp.update();
//        double botx = hardware.pp.getPosX(DistanceUnit.INCH);
//        double boty = hardware.pp.getPosY(DistanceUnit.INCH);
//        double botheading = hardware.pp.getHeading(AngleUnit.RADIANS);
        if (!Values.farGoal && boty > Values.FAR_ON) {
            Values.farGoal = true;
        } else if (Values.farGoal && boty < Values.FAR_OFF) {
            Values.farGoal = false;
        }

        if (Values.team == Values.Team.BLUE) {
            Values.goalX = 84.0;
            if (Values.farGoal) {
                Values.goalY =  83.0;
            } else {
                Values.goalY =  52.0;
            }

        } else {
            Values.goalX = 57.56;
            if (Values.farGoal) {
                Values.goalY =  88.0;
            } else {
                Values.goalY =  58.0;
            }
        }
        robot.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );
        double targetTurretTicks = turret.Autoaim(
                botx,
                boty,
                botheading,
                Values.goalX,
                Values.goalY,
                hardware.ll
        );
//        if (gamepad1.circle){///135.07, 4.58
////            hardware.pp.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
//            robot.setPose(new Pose(135.07, 4.58, Math.toRadians(0)));
//        }
//        if (gamepad1.x){
//            hardware.ll.pause();
//            hardware.ll.start();
//            Shooter.manualRelocalize(robot);
//        }

        if (leftBumperPressed && rightBumperPressed && Values.mode != Values.Modes.SHOOTING) {
            if (Team_stopwatch.elapsedTime() > 1000 && !hasSwitched) {
                Values.team = (Values.team == Values.Team.BLUE) ? Values.Team.RED : Values.Team.BLUE;
                hasSwitched = true; // Prevents re-triggering while holding
            }
        } else {
            Team_stopwatch.start();
            hasSwitched = false;    // Reset when bumpers are released
        }

        switch (Values.mode) {
            case INTAKING:
//                hardware.transfer.setPower(gamepad1.circle ? 1 : 0);
//                hardware.intake.setPower(gamepad1.circle ? 1 : 0);
                hardware.limiter.setPosition(Values.LIMITER_CLOSED);
                stopwatch.start();
                break;
            case SHOOTING:
                hardware.limiter.setPosition(Values.LIMITER_OPEN);
                if (stopwatch.elapsedTime() > 300) {
                    hardware.intake.setPower(1);
                    hardware.transfer.setPower(1);
                }
                break;
        }
//        if (Math.abs(gamepad2.left_stick_x) > 0.01) {
//            double manualPower = gamepad2.left_stick_x;
//            double servoPos1 = (manualPower + 1.0) / 2.0;
//            double servoPos2 = servoPos1;
//
//            hardware.turret1.setPosition(servoPos1);
//            hardware.turret2.setPosition(servoPos2);
//        }
        if (gamepad1.dpad_left && !Shooter.lastDpadleft) {
            Shooter.hoodpos = Range.clip(Shooter.hoodpos + Shooter.HOOD_OFFSET, 0.01, 0.37);
        } else if (gamepad1.dpad_right && !Shooter.lastDpadright) {
            Shooter.hoodpos = Range.clip(Shooter.hoodpos - Shooter.HOOD_OFFSET, 0.01, 0.37);
        }
        if (gamepad1.dpad_up && !Shooter.lastDpadUp) {
            Shooter.flywheelOffset = Shooter.flywheelOffset+Shooter.SHOOTER_OFFSET;
//            angle += 0.01;
        }
        if (gamepad1.dpad_down && !Shooter.lastDpadDown) {
            Shooter.flywheelOffset = Shooter.flywheelOffset-Shooter.SHOOTER_OFFSET;
//            angle -= 0.01;
        }
        if (leftBumperPressed && Values.mode == Values.Modes.SHOOTING) {
            Values.mode = Values.Modes.INTAKING;
        } else if (rightBumperPressed && Values.mode == Values.Modes.INTAKING) {
            Values.mode = Values.Modes.SHOOTING;
        }
        if (gamepad1.left_bumper) {
            hardware.intake.setPower(1);
            hardware.transfer.setPower(0.5);
        } else if (Values.mode != Values.Modes.SHOOTING) {
            hardware.transfer.setPower(0);
            hardware.intake.setPower(0);
        }


        Shooter.lastDpadleft = gamepad1.dpad_left;
        Shooter.lastDpadright = gamepad1.dpad_right;
        Shooter.lastDpadUp = gamepad1.dpad_up;
        Shooter.lastDpadDown = gamepad1.dpad_down;
        /// teleop dt

        //            double y = gamepad1.left_stick_y;
//            double x = -gamepad1.left_stick_x * 1.1;
//            double rx = -gamepad1.right_stick_x;
//            double denom = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
//
//            hardware.leftFront.setPower((y + x + rx) / denom);
//            hardware.leftBack.setPower((y - x + rx) / denom);
//            hardware.rightFront.setPower((y - x - rx) / denom);
//            hardware.rightBack.setPower((y + x - rx) / denom);
        ///
        double targetHoodPos = Range.clip(Shooter.hoodpos + Shooter.HOOD_OFFSET, 0.01, 0.37);
        hardware.hood.setPosition(targetHoodPos);
        double targetRPM = Shooter.rpmComp(Turret.Distance(botx, boty, Values.goalX, Values.goalY));
        double targetVel = targetRPM + Shooter.flywheelOffset;
//            double targetVel = Shooter.flywheel_Values.flywheelTarget + Shooter.flywheelOffset;
        double currentVel = shooter.flywheel(hardware.flywheel, targetVel);
        double target_zero = 0;
//            double pos = turret.Turret_PID(hardware, target_zero);
        double pos = turret.Turret_PID(hardware, targetTurretTicks);
        double turretEncoder = hardware.turret.getCurrentPosition();
        ///flywheel
        telemetry.addData("connection info",hardware.ll.getConnectionInfo());
        telemetry.addData("servo val", Values.angle);
        telemetry.addData("Target", targetVel);
        telemetry.addData("Current", currentVel);
//        telemetry.addData("limiter pos", hardware.limiter.getPosition());
        telemetry.addData("hood pos", hardware.hood.getPosition());
        telemetry.addData("mode", Values.mode);
        telemetry.addData("dist",Turret.Distance(botx, boty, Values.goalX, Values.goalY));
        ///turret
        telemetry.addData("target turret",targetTurretTicks);
        telemetry.addData("Turret current", turretEncoder);
        telemetry.addData("Turret pos", pos);
        telemetry.addData("heading",(botheading));
        telemetry.addData("x", botx);
        telemetry.addData("y", boty);
        telemetry.addData("robot pose", robot.pose());
        telemetry.addData("team", Values.team);
//            telemetry.addData("connection info",hardware.ll.getConnectionInfo());

        telemetry.update();

    }
}
///tmrw check Telemetry robot.getPose() and hardware.pp.getPosX/Y/Heading .
/// also Spin 360° in place if x,y within ~1 in of start and If  ~9 in, offsets are wrong
/// TODO LIST - limelight,hood comp?,rpm comp,autoaim
/// THE NEW SERVOS ARE IntakeR IntakeL
///& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" connect 192.168.43.1:5555
//& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" disconnect 192.168.43.1:5555
///$adb = "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe"; & $adb disconnect 192.168.43.1:5555; & $adb connect 192.168.43.1:5555
///& $adb kill-server
/// & $adb start-server
/// & $adb connect 192.168.43.1:5555
///$env:JAVA_HOME = "C:\Program Files\Android\Android Studio\jbr"; $adb = "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe"; & $adb connect 192.168.43.1:5555; .\gradlew.bat installDebug; & $adb disconnect 192.168.43.1:5555