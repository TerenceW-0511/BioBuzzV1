package org.firstinspires.ftc.teamcode.pedro.Autons;

import static org.firstinspires.ftc.teamcode.pedro.teleop.subsystems.Shooter.flywheel_Values.flywheelTarget;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.skeletonarmy.marrow.weaver.PedroPathingConverter;
import com.skeletonarmy.marrow.weaver.Weaver;
import com.skeletonarmy.marrow.weaver.PathResult;
import com.skeletonarmy.marrow.weaver.PathConfig;
import com.skeletonarmy.marrow.weaver.HeadingPolicy;
import com.skeletonarmy.marrow.zones.CompositeZone;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.CircleZone;
import com.skeletonarmy.marrow.zones.PolygonZone;
import com.skeletonarmy.marrow.zones.Zone;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.hivemind.AprilTagConfig;
import org.firstinspires.ftc.teamcode.pedro.hivemind.AprilTagTargeting;
import org.firstinspires.ftc.teamcode.pedro.hivemind.LimelightBridge;
import org.firstinspires.ftc.teamcode.pedro.teleop.Values;
import org.firstinspires.ftc.teamcode.pedro.teleop.subsystems.Hardware;
import org.firstinspires.ftc.teamcode.pedro.teleop.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.subsystems.Turret;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;

import java.util.List;

/**
 * Autonomous OpMode demonstrating vision-guided path generation and obstacle avoidance
 * using Marrow's Weaver path planner and Pedro Pathing.
 *
 * <p>This OpMode performs the following operational pipeline during initialization:
 * <ol>
 *   <li>Queries the Limelight vision system for AprilTag/fiducial detections via {@link LimelightBridge}.</li>
 *   <li>Evaluates targets using scoroability rules (such as roll limits and alliance filters)
 *       via {@link AprilTagTargeting} and checks whether the nearest cell is tipped.</li>
 *   <li>Configures the robot's physical footprint and clearance margins via {@link PathConfig},
 *       and establishes obstacle exclusion zones (such as hive support structures).</li>
 *   <li>Computes an obstruction-free trajectory to the target scoring position using
 *       {@link Weaver} and converts the result into a Pedro Pathing path.</li>
 * </ol>
 */
@Autonomous(name = "Example Vision Weaver Auto", group = "Autonomous")
public class ExampleVisionWeaverAuto extends OpMode {
    private Follower follower;
    private Hardware hardware;
    private int pathState = 0;
    private double rpmError = 0;
    private ElapsedTime pathTimer;
    private double flywheelTarget = 0, currentVel = 0, lastTurretTarget = 0, dist = 0;

    private PathResult farRed;
    private PathResult closeRed;
    private Shooter shooter;

    private Turret turret;

    /**
     * Initializes the robot hardware, follower, vision system, and generates
     * a collision-aware path to the best detected scoring target.
     *
     * <p>Runs once when the driver presses INIT on the Driver Station. If no valid
     * untipped target is found, appropriate diagnostic telemetry is displayed.
     */
    @Override
    public void init() {
        pathTimer = new ElapsedTime();
        follower = Constants.create(hardwareMap);
        hardware = new Hardware(hardwareMap);
        shooter = new Shooter();
        turret = new Turret();
        hardware.turret.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        hardware.turret.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        Values.team = Values.Team.BLUE;
        Values.farGoal = false;
        Values.goalX = 80.5;
        Values.goalY =  57.5;
        Shooter.flywheelOffset = 0;
        Shooter.hoodpos = Values.HOOD_MAX;

        hardware.flower.setPosition(Values.flowerRampOff);
        hardware.limiter.setPosition(Values.LIMITER_CLOSED);
        pathTimer = new ElapsedTime();
        hardware = new Hardware(hardwareMap, true);
        follower = Constants.create(hardwareMap);
        AprilTagConfig tagConfig = new AprilTagConfig();


        List<AprilTagDetection> detections = LimelightBridge.toDetections(hardware.ll.getLatestResult(), tagConfig);


        AprilTagDetection target = AprilTagTargeting.bestTarget(detections, tagConfig);

        boolean tipped = target != null
                && target.ftcPose != null
                && Math.abs(target.ftcPose.pitch - tagConfig.hiveBaselinePitchDeg) > tagConfig.hiveTippedThresholdDeg;

        if (target == null) {
            telemetry.addLine(AprilTagTargeting.noTargetReason(detections, tagConfig));
        } else if (tipped) {
            telemetry.addLine("Nearest target cell is tipped — skip or re-evaluate");
        } else if (target.ftcPose != null) {

            PathConfig pathConfig = new PathConfig()
                    .robotWidth(12.4409)
                    .robotHeight(16.2992)
                    .intakeWidth(10.4409)
                    .clearance(4.0);

            Weaver.setConfig(pathConfig);

            Point scoringPoint = (target != null && target.ftcPose != null)
                    ? computeTargetPoint(follower.pose(), target.ftcPose)
                    : new Point(48.0, 48.0);


            PolygonZone leftHiveZone = new PolygonZone(new Point(45, 50), 3.5, 38.95);            // Compute desired field target Point
            PolygonZone rightHiveZone = new PolygonZone(new Point(95, 50), 3.5, 38.95);
            CompositeZone HiveObs = new CompositeZone(leftHiveZone, rightHiveZone);


//            farRed = Weaver.builder()
//                    .start(PedroPathingConverter.toPoint(follower.pose()))
//                    .end(new Point(39.58, 118.85, 0))
//                    .addTarget(scoringPoint, HeadingPolicy.FREE)
//                    .addObstacle(HiveObs)
//                    .maxTargets(4)
//                    .build();
            closeRed = Weaver.builder()
                    .start(PedroPathingConverter.toPoint(follower.pose()))
                    .end(new Point(26.32, 18.45, 0))
                    .addTarget(scoringPoint, HeadingPolicy.FREE)
                    .addObstacle(HiveObs)
                    .maxTargets(4)
                    .build();
            pathState = 0;
            telemetry.update();
        }
    }

    /**
     * Computes the absolute field target {@link Point} corresponding to a vision detection
     * relative to the robot's current pose.
     *
     * <p>Transforms relative range and bearing measurements into global Cartesian field coordinates
     * by factoring in the robot's current heading.
     *
     * @param robotPose the current pose of the robot on the field
     * @param pose      the FTC relative pose of the target from the vision processor
     * @return the computed global field target point
     */


    /**
     * Continuously updates the Pedro Pathing follower during autonomous execution.
     *
     * <p>Called repeatedly in a loop after the driver presses START until the OpMode stops.
     */
    public void setPathState(int newState) {
        pathState = newState;
        pathTimer.reset();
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
    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                follower.follow(PedroPathingConverter.toPath(closeRed));
                pathTimer.reset();
                setPathState(1);
                break;

            case 1:
                intake();
                if (!follower.isBusy()) {
                    pathTimer.reset();
                    setPathState(2);
                }
                break;

            case 2:
                hardware.limiter.setPosition(Values.LIMITER_OPEN);
                if (!follower.isBusy() && rpmError < 40 && pathTimer.milliseconds() > 2500) {
                    shoot();
                    if (pathTimer.milliseconds() > 5000) {
                        setPathState(-1);
                    }
                }
                break;
            case -1:
                hardware.intake.setPower(0.0);
                hardware.transfer.setPower(0.0);
                break;
        }
    }
    @Override
    public void loop() {
        rpmError = Math.abs(currentVel - flywheelTarget);
        follower.update();
        double botX = follower.pose().x();
        double botY = follower.pose().y();
        double botHeading = follower.pose().heading();
        hardware.pp.update();

        flywheelTarget = Shooter.rpmComp(dist) + Shooter.flywheelOffset;
        currentVel = shooter.flywheel(hardware.flywheel, flywheelTarget);

        hardware.hood.setPosition(Shooter.hoodpos);

        lastTurretTarget = turret.Autoaim(botX, botY, botHeading, Values.goalX, Values.goalY, hardware.ll, hardware.turret.getCurrentPosition());
        turret.Turret_PID(hardware, lastTurretTarget);

        autonomousPathUpdate();

        telemetry.addData("Path State", pathState);
        telemetry.update();
    }

    private Point computeTargetPoint(Pose robotPose, AprilTagPoseFtc pose) {
        double range = pose.range;
        double bearing = Math.toRadians(pose.bearing);
        double globalHeading = robotPose.heading() + bearing;
        double targetX = robotPose.x() + range * Math.cos(globalHeading);
        double targetY = robotPose.y() + range * Math.sin(globalHeading);
        return new Point(targetX, targetY);
    }
}