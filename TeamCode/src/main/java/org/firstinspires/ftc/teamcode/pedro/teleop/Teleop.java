package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.util.Timing;
import com.skeletonarmy.marrow.prompts.OptionPrompt;
import com.skeletonarmy.marrow.prompts.Prompter;
import com.skeletonarmy.marrow.telemetry.MarrowTelemetry;
//47 to 79
import java.util.List;
import java.util.concurrent.TimeUnit;

import com.skeletonarmy.marrow.telemetry.modifiers.ItalicModifier;
import com.skeletonarmy.marrow.weaver.Weaver;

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

    private Prompter prompter;
    private boolean turretZeroOverride = false;
    private Shooter shooter;
    private Timing.Stopwatch stopwatch;

    private Timing.Stopwatch Team_stopwatch;

    private Follower robot;

    private Turret turret;
    private final boolean hasSwitched = false;

//    boolean rightTriggerPressed = gamepad1.right_trigger > 0.5;
//    boolean lastRightTrigger = rightTriggerPressed;


    @Override
    public void init() {
        prompter = new Prompter(telemetry, gamepad1, gamepad2)
                .prompt("team", new OptionPrompt<>("Select Team", Values.Team.class))
                .then((Values.Team selectedTeam) -> {
                    Values.team = selectedTeam;
                })
                .prompt("startPose", new OptionPrompt<>("Select Start Pose", Values.poseNames))
                .then((String selectedPoseName) -> {
                    for (int i = 0; i < Values.poseNames.length; i++) {
                        if (Values.poseNames[i].equals(selectedPoseName)) {
                            Values.currentPoseIndex = i;
                            break;
                        }
                    }
                    if (Values.robotPose == null) {
                        robot.setPose(Values.presetPoses[Values.currentPoseIndex]);
                        robot.update();
                    }
                })
                .showSummary();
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

        if (Values.robotPose != null) {
            robot.setPose(Values.robotPose);
        } else {
            robot.setPose(Values.presetPoses[Values.currentPoseIndex]);
        }
        robot.update();
        hardware.flower.setPosition(Values.flowerRampOff);
        Values.farGoal = false;
        Values.mode = Values.Modes.INTAKING;
        hardware.ll.setPollRateHz(100);
    }

    @Override
    public void init_loop() {

        if (gamepad1.triangleWasPressed()) {
            hardware.turret.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
            hardware.turret.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        }

        prompter.run();

        if (prompter.isCompleted()) {
            telemetry.addData("team :", Values.team);
            telemetry.addData("pose", Values.robotPose != null ? "FROM AUTO" : "fallback", robot.pose().x(), robot.pose().y(), Math.toDegrees(robot.pose().heading()));
            telemetry.addData("turret", "%.1f deg  (TRIANGLE = zero it, only if it points straight forward)", Turret.ticksToDegrees(hardware.turret.getCurrentPosition()));
            telemetry.addData("Start Pose", Values.poseNames[Values.currentPoseIndex] + " (" + Values.presetPoses[Values.currentPoseIndex] + ")");
            telemetry.update();
        }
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
        boolean leftBumperPressed = gamepad1.leftBumperWasPressed();
        boolean rightBumperPressed = gamepad1.rightBumperWasPressed();
        boolean squarePressed = gamepad1.squareWasPressed();

        /// goal distinction
        if (Values.team == Values.Team.BLUE) {
            Values.goalX = 80.5;
            if (Values.farGoal) {
                Values.goalY =  80.5;
            } else {
                Values.goalY =  57.5;
            }

        } else {
            Values.goalX = 57.5;
            if (Values.farGoal) {
                Values.goalY =  80.5;
            } else {
                Values.goalY =  57.5;
            }
        }


        if (squarePressed && !gamepad1.left_bumper && Values.flower != Values.Flower.FLOWER_ON ){
            hardware.flower.setPosition(Values.flowerRampOn);
            Values.flower = Values.Flower.FLOWER_ON;
        } else if (squarePressed && !gamepad1.left_bumper && Values.flower != Values.Flower.FLOWER_OFF){
            hardware.flower.setPosition(Values.flowerRampOff);
            Values.flower = Values.Flower.FLOWER_OFF;
        }
        robot.update();
        double botx = robot.pose().x();
        double boty = robot.pose().y();
        double botheading = robot.pose().heading();
        hardware.pp.update();

        if (!Values.farGoal && boty > Values.FAR_ON) {
            Values.farGoal = true;
            turret.filteredX = 0;
        } else if (Values.farGoal && boty < Values.FAR_OFF) {
            Values.farGoal = false;
            turret.filteredX = 0;
        }

        robot.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );

        if (gamepad1.circleWasPressed()){
            hardware.ll.pause();
            hardware.ll.start();
            Shooter.manualRelocalize(robot, turret);
        }
//        if (rightTriggerPressed && !lastRightTrigger) {
//            Values.team = (Values.team == Values.Team.BLUE) ? Values.Team.RED : Values.Team.BLUE;
//            hardware.ll.pipelineSwitch(Values.team == Values.Team.RED ? 1 : 2);
//            turret.filteredX = 0;
//        }
        if (gamepad1.aWasPressed() && gamepad1.left_bumper) {
            Values.team = (Values.team == Values.Team.BLUE) ? Values.Team.RED : Values.Team.BLUE;
            if (Values.team == Values.Team.RED){
                hardware.ll.pipelineSwitch(1);
            }else{
                hardware.ll.pipelineSwitch(2);
            }
            turret.filteredX = 0;
        }
        if (gamepad1.left_bumper && gamepad1.triangleWasPressed()) {
            turretZeroOverride = !turretZeroOverride;
        }

// Determine target ticks: if override is active, stay at 0; otherwise use Autoaim
        double targetTurretTicks;
        if (turretZeroOverride) {
            targetTurretTicks = 0; // Locked at zero until you toggle it again
        } else {
            targetTurretTicks = turret.Autoaim(
                    botx,
                    boty,
                    botheading,
                    Values.goalX,
                    Values.goalY,
                    hardware.ll,
                    hardware.turret.getCurrentPosition()
            );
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
                if (stopwatch.elapsedTime() > 400) {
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
            turret.currentOffsetDeg += 1;
        } else if (gamepad1.dpad_right && !Shooter.lastDpadright) {
            turret.currentOffsetDeg -= 1;
        }
        if (gamepad1.dpad_up && !Shooter.lastDpadUp) {
            Shooter.flywheelOffset = Shooter.flywheelOffset+Shooter.SHOOTER_OFFSET;
//            angle += 0.01;
        }
        if (gamepad1.dpad_down && !Shooter.lastDpadDown) {
            Shooter.flywheelOffset = Shooter.flywheelOffset-Shooter.SHOOTER_OFFSET;
//            angle -= 0.01;
        }
            if (!gamepad1.right_bumper && !gamepad1.x && leftBumperPressed && Values.mode == Values.Modes.SHOOTING) {
                Values.mode = Values.Modes.INTAKING;
            } else if (!gamepad1.left_bumper && rightBumperPressed && Values.mode == Values.Modes.INTAKING) {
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
//        double targetHoodPos = Range.clip(Shooter.hoodpos + Shooter.HOOD_OFFSET, 0.01, 0.37);
//        hardware.hood.setPosition(targetHoodPos);
        double targetRPM = Shooter.rpmComp(Turret.Distance(botx, boty, Values.goalX, Values.goalY));
//        double targetRPM = 1500;
        double targetVel = targetRPM + Shooter.flywheelOffset;
//            double targetVel = Shooter.flywheel_Values.flywheelTarget + Shooter.flywheelOffset;
        double currentVel = shooter.flywheel(hardware.flywheel, targetVel);
        double target_zero = 0;
//            double pos = turret.Turret_PID(hardware, target_zero);
        double pos = turret.Turret_PID(hardware, targetTurretTicks);
        double turretEncoder = hardware.turret.getCurrentPosition();
        /// always check loop times(ms)
//        telemetry.addData("Loop Time ms", String.valueOf(loopTimeMs), new ItalicModifier());
        telemetry.addData("AprilTag ID", turret.getID(hardware.ll));
//        telemetry.addData("AprilTag Offset", "%.2f deg", turret.lastAprilTagOffset);
        telemetry.addData("turret.currentOffsetDeg ", turret.currentOffsetDeg );
        telemetry.addData("connection info",hardware.ll.getConnectionInfo());
        telemetry.addData("Target", targetVel);
        telemetry.addData("Current", currentVel);
//        telemetry.addData("limiter pos", hardware.limiter.getPosition());
        telemetry.addData("hood pos", hardware.hood.getPosition());
        telemetry.addData("mode", Values.mode);
        telemetry.addData("dist",Turret.Distance(botx, boty, Values.goalX, Values.goalY));
        ///turret
        telemetry.addData("goalx", Values.goalX);
        telemetry.addData("goaly", Values.goalY);
        telemetry.addData("filteredX", turret.filteredX);
        telemetry.addData("target turret",targetTurretTicks);
        telemetry.addData("Turret current", turretEncoder);
        telemetry.addData("Turret pos", pos);
        telemetry.addData("heading",(botheading));
        telemetry.addData("x", botx);
        telemetry.addData("y", boty);
        telemetry.addData("robot pose", robot.pose());
        telemetry.addData("team", Values.team);
        telemetry.addData("Turret Zero Override", turretZeroOverride);
        telemetry.addData("curlocal",Values.currentlocal);
        telemetry.update();

    }
}
/// TODO LIST -
//$env:JAVA_HOME = "C:\Program Files\Android\Android Studio\jbr"; $adb = "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe"; & $adb connect 192.168.43.1:5555; .\gradlew.bat installDebug; & $adb disconnect 192.168.43.1:5555