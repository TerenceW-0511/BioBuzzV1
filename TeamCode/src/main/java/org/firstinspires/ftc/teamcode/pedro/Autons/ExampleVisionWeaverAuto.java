package org.firstinspires.ftc.teamcode.pedro.Autons;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import com.skeletonarmy.marrow.weaver.PedroPathingConverter;
import com.skeletonarmy.marrow.weaver.Weaver;
import com.skeletonarmy.marrow.weaver.PathResult;
import com.skeletonarmy.marrow.weaver.PathConfig;
import com.skeletonarmy.marrow.weaver.HeadingPolicy;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.CircleZone;
import com.skeletonarmy.marrow.zones.Zone;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.hivemind.AprilTagConfig;
import org.firstinspires.ftc.teamcode.pedro.hivemind.AprilTagTargeting;
import org.firstinspires.ftc.teamcode.pedro.hivemind.LimelightBridge;
import org.firstinspires.ftc.teamcode.pedro.teleop.subsystems.Hardware;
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

    /**
     * Initializes the robot hardware, follower, vision system, and generates
     * a collision-aware path to the best detected scoring target.
     *
     * <p>Runs once when the driver presses INIT on the Driver Station. If no valid
     * untipped target is found, appropriate diagnostic telemetry is displayed.
     */
    @Override
    public void init() {
        hardware = new Hardware(hardwareMap, true);
        follower = Constants.create(hardwareMap);
        AprilTagConfig tagConfig = new AprilTagConfig();

        // 1. Get detections from LimelightBridge using Limelight
        List<AprilTagDetection> detections = LimelightBridge.toDetections(hardware.ll.getLatestResult(), tagConfig);

        // 2. Pick the best scorable target and check if the nearest cell is tipped
        AprilTagDetection target = AprilTagTargeting.bestTarget(detections, tagConfig);

        boolean tipped = target != null
                && target.ftcPose != null
                && Math.abs(target.ftcPose.pitch - tagConfig.hiveBaselinePitchDeg) > tagConfig.hiveTippedThresholdDeg;

        if (target == null) {
            telemetry.addLine(AprilTagTargeting.noTargetReason(detections, tagConfig));
        } else if (tipped) {
            telemetry.addLine("Nearest target cell is tipped — skip or re-evaluate");
        } else if (target.ftcPose != null) {
            // 3. Configure Marrow's Weaver footprint & obstacle zones globally
            PathConfig pathConfig = new PathConfig()
                    .robotWidth(18.0)
                    .robotHeight(18.0)
                    .intakeWidth(8.0)
                    .clearance(4.0);

            Weaver.setConfig(pathConfig);

            // Example obstacle Zone (e.g., hive structure)
            Zone hiveObstacle = new CircleZone(new Point(0.0, 0.0), 12.0);

            // Compute desired field target Point
            Point scoringPoint = computeTargetPoint(follower.pose(), target.ftcPose);

            // 4. Generate a collision-aware path and follow it with Pedro Pathing
            PathResult result = Weaver.builder()
                    .start(PedroPathingConverter.toPoint(follower.pose()))
                    .addTarget(scoringPoint, HeadingPolicy.LOCKED)
                    .addObstacle(hiveObstacle)
                    .build();

            follower.follow(PedroPathingConverter.toPath(result));
        }
        telemetry.update();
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
    private Point computeTargetPoint(Pose robotPose, AprilTagPoseFtc pose) {
        double range = pose.range;
        double bearing = Math.toRadians(pose.bearing);
        double globalHeading = robotPose.heading() + bearing;
        double targetX = robotPose.x() + range * Math.cos(globalHeading);
        double targetY = robotPose.y() + range * Math.sin(globalHeading);
        return new Point(targetX, targetY);
    }

    /**
     * Continuously updates the Pedro Pathing follower during autonomous execution.
     *
     * <p>Called repeatedly in a loop after the driver presses START until the OpMode stops.
     */
    @Override
    public void loop() {
        follower.update();
    }
}