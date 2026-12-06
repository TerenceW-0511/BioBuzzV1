package org.firstinspires.ftc.teamcode.pedro.teleop.Autons;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.teleop.Values;
import org.firstinspires.ftc.teamcode.pedro.teleop.subsystems.Hardware;
import org.firstinspires.ftc.teamcode.pedro.teleop.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.subsystems.Turret;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red two tip", group = "Autonomous")
public class Red_Twotip extends OpMode{
    private Follower follower;
    public Hardware hardware;
    public Shooter shooter;
    public Turret turret;
    private double rpmError = 0;

    private ElapsedTime pathTimer;
    private int pathState = 0;
    public static double SPOOL_UP_MS = 400;       // Time for flywheel & turret to get ready
    public static double PRELOAD_BURST_MS = 2000; // Duration to feed all 4 preload pollen
    public static double GARDEN_DWELL_MS = 800;   // Duration to intake at garden

    private boolean spinning = false;
    private double flywheelTarget = 0, currentVel = 0, lastTurretTarget = 0, dist = 0;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(53.0044, 8.5286, 90);
    private final Pose path1 = poseFactory.of(22.8717, 46.3966, 180);
    private final Pose path1Control1 = poseFactory.of(42.7296, 48.0605, 0);
    private final Pose point2 = poseFactory.of(15.8579, 46.486, 180);
    private final Pose point3 = poseFactory.of(28.8359, 46.4296, 179.7511);
    private final Pose point4 = poseFactory.of(46.675, 127.2547, 270);

    private final Pose retake = poseFactory.of(23.5, 46.5
            , 0);
    private final Pose point4Control1 = poseFactory.of(19.1595, 90.0058, 0);
    private final Pose point4Segment1Start = poseFactory.of(46.675, 127.2547, 180);
    private final Pose point4Segment1End = poseFactory.of(46.675, 127.2547, -90);
    private final Pose point5 = poseFactory.of(46.5787, 132.7566, 90.849);
    private final Pose point6Start = poseFactory.of(46.5787, 123.7566, 90);
    private final Pose point6 = poseFactory.of(30.7494, 119.297, 0);
    private final Pose point6Control1 = poseFactory.of(45.5373, 107.3206, 0);
    private final Pose point7 = poseFactory.of(11.7511, 94.9052, 0);
    private final Pose point7Control1 = poseFactory.of(32.3604, 87.3002, 0);

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path retake() {
        return Paths.line(point2, retake).constant(point2);
    }
    public Path goBackIn() {
        return Paths.line(retake, point2).constant(point2);
    }


    public Path path2() {
        return Paths.line(path1, point2).constant(point2);
//                .with( Constants.foresightConfig.maxPathSpeed.at(0.4));
    }

    public Path path3() {
        return Paths.line(point2, point3).reverseTangent();
    }

    public Path path4() {
        return Paths.curve(point3, point4Control1, point4).heading(Interpolator.piecewise().until(1, Interpolator.linear(point4Segment1Start, point4Segment1End)));
    }

    public Path path5() {
        return Paths.line(point4, point5).tangent();
//                .with( Constants.foresightConfig.maxPathSpeed.at(0.4));
    }

    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.curve(point6, point7Control1, point7).constant(point7);
    }

    public void setPathState(int newState) {
        pathState = newState;
        pathTimer.reset();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                hardware.limiter.setPosition(Values.LIMITER_OPEN);
                if (!follower.isBusy() && rpmError<40 && pathTimer.milliseconds() > 4000) {
                    shoot();
                    if (pathTimer.milliseconds() > 5000) {
                        setPathState(1);
                    }
                }
                break;

            case 1:
                if (!follower.isBusy()) {
                    move();
                    hardware.flower.setPosition(Values.flowerRampOn);
                    follower.follow(path1());
                    setPathState(2);
                }
                break;

            case 2:
                if (!follower.isBusy()) {
                    follower.follow(path2());
                        intake();
                        setPathState(21);
                }
                break;
            case 21:
                if (pathTimer.milliseconds() > 2000) {
                    intake();
                    follower.follow(path3());
                    setPathState(200);
                }
                break;
            case 200:
                follower.follow(retake());
                setPathState(201);
                break;

            case 201:
                if (!follower.isBusy()) {
                    intake();
                    follower.follow(goBackIn());
                    setPathState(30);
                }
                break;
            case 30:
            if (pathTimer.milliseconds() > 1000) {
                hardware.flower.setPosition(Values.flowerRampOff);
                intake();
                follower.follow(path3());
                setPathState(3);
            }
            case 3:
                if (!follower.isBusy()) {
                    move();
                    hardware.hood.setPosition(0.35);
                    follower.follow(path4());
                    setPathState(101);
                }
                break;
            case 101:
                if (!follower.isBusy() && rpmError<40 && pathTimer.milliseconds() > 3000) {
                    hardware.limiter.setPosition(Values.LIMITER_OPEN);
                    if (rpmError < 40 && pathTimer.milliseconds() > 4000) {
                        hardware.flower.setPosition(Values.flowerRampOn);
                        shoot();
                        if (pathTimer.milliseconds() > 8000) {
                            setPathState(6);
                        }
                    }
                }
                break;
            case 6:
                if (!follower.isBusy()) {
                    follower.follow(path5());
                    intake();
                    setPathState(20);
                }
                break;
            case 20:
                if (pathTimer.milliseconds() > 4000) {
                    hardware.flower.setPosition(Values.flowerRampOff);
                    move();
                    follower.follow(path6());
                    setPathState(102);
                }
                break;
            case 102:
                hardware.limiter.setPosition(Values.LIMITER_OPEN);
                if (!follower.isBusy() && rpmError<40 && pathTimer.milliseconds() > 2500) {
                    shoot();
                    if (pathTimer.milliseconds() > 5000) {
                        setPathState(7);
                    }
                }
                break;
            case 7:
                if (!follower.isBusy()) {
                    move();
                    follower.follow(path7());
                    setPathState(-1);
                }
                break;
            case -1:
                break;
        }
    }

    public void shoot() {
        hardware.intake.setPower(1.0);
        hardware.transfer.setPower(1.0);
    }


    public void intake() {
        hardware.limiter.setPosition(Values.LIMITER_CLOSED);
        hardware.intake.setPower(1.0);
        hardware.transfer.setPower(1.0);
    }

    public void move() {
        hardware.limiter.setPosition(Values.LIMITER_CLOSED);
        hardware.intake.setPower(0);
        hardware.transfer.setPower(0);
    }

    @Override
    public void init() {
        pathTimer = new ElapsedTime();
        follower = Constants.create(hardwareMap);
        hardware = new Hardware(hardwareMap);
        shooter = new Shooter();
        turret = new Turret();

        hardware.turret.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        hardware.turret.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        Values.team = Values.Team.RED;
        Values.farGoal = false;
        Values.goalX = 57.5;
        Values.goalY =  57.5;
        Shooter.flywheelOffset = 0;
        Shooter.hoodpos = Values.HOOD_MAX;

        hardware.flower.setPosition(Values.flowerRampOff);
        hardware.limiter.setPosition(Values.LIMITER_CLOSED);
//        hardware.hood.setPosition(0.37);
        hardware.intake.setPower(0);
        hardware.transfer.setPower(0);

        hardware.ll.setPollRateHz(100);

        follower.setPose(start);
        follower.update();
        lastTurretTarget = 0;
    }

    @Override
    public void init_loop() {
        turret.Turret_PID(hardware, 0);
    }

    @Override
    public void start() {
        turret.filteredX = 0;
        Values.turretOverride = 0;
        hardware.ll.pipelineSwitch(1);
        hardware.ll.start();
        setPathState(0);
    }
    @Override
    public void stop() {
        if (follower != null) {
            Values.robotPose = follower.pose();
        }
    }

    @Override
    public void loop() {
        follower.update();
        if (Values.farGoal) {
            Values.goalY =  80.5;
        } else {
            Values.goalY =  57.5;
        }
        rpmError = Math.abs(currentVel - flywheelTarget);
        double botX = follower.pose().x();
        double botY = follower.pose().y();
        double botHeading = follower.pose().heading();
        dist = Turret.Distance(botX, botY, Values.goalX, Values.goalY);
//        flywheelTarget = Shooter.rpmComp(dist) + Shooter.flywheelOffset;
//        currentVel = shooter.flywheel(hardware.flywheel, flywheelTarget);
//        if (spinning) {
//            flywheelTarget = Shooter.rpmComp(dist) + Shooter.flywheelOffset;
//            currentVel = shooter.flywheel(hardware.flywheel, flywheelTarget);
//        } else {
//            flywheelTarget = Shooter.IDLE_SPEED;
//        }
        if (!Values.farGoal && botY > Values.FAR_ON) {
            Values.farGoal = true;
            turret.filteredX = 0;
        } else if (Values.farGoal && botY < Values.FAR_OFF) {
            Values.farGoal = false;
            turret.filteredX = 0;
        }
        if (Values.farGoal) {
            Values.goalY =  80.5;
        } else {
            Values.goalY =  57.5;
        }
        flywheelTarget = Shooter.rpmComp(dist) + Shooter.flywheelOffset;
        currentVel = shooter.flywheel(hardware.flywheel, flywheelTarget);

        hardware.hood.setPosition(Shooter.hoodpos);

        lastTurretTarget = turret.Autoaim(botX, botY, botHeading, Values.goalX, Values.goalY, hardware.ll, hardware.turret.getCurrentPosition());
        turret.Turret_PID(hardware, lastTurretTarget);

        autonomousPathUpdate();

        telemetry.addData("Path State", pathState);
        telemetry.addData("current offset",turret.currentOffsetDeg);
        telemetry.addData("x", botX);
        telemetry.addData("y", botY);
        telemetry.addData("heading", botHeading);
        telemetry.addData("dist", dist);
        telemetry.addData("flywheel tgt/cur", flywheelTarget + " / " + currentVel);
        telemetry.addData("rpm error", rpmError);
        telemetry.addData("turret err", lastTurretTarget - hardware.turret.getCurrentPosition());
        if (follower.currentPath() != null) {
            telemetry.addData("Path distance remaining", follower.distanceToEndpoint());
        }
        telemetry.update();
    }
}
