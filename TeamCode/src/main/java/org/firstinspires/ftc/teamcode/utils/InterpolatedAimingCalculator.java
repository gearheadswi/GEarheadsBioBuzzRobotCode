package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.ShotParams;

public class InterpolatedAimingCalculator extends AimingCalculator {
    private static final int MAX_ITERATIONS = 3;

    public static double getHoodAngle(double distance){
        return ShotParams.LaunchAngle.forDistance(distance);
    }

    public static double getTargetSpeed(double distance){
        return ShotParams.Velocity.forDistance(distance);
    }

    public static TheoreticalLaunchConfiguration aimAtTarget(TeamColor team, Pose robotPose) {
        Pose target = getTargetPose(team, robotPose);
        Pose turretCenter = getTurretCenter(robotPose);
        double distance = getTargetDistance(team, turretCenter);

        double hoodAngle = ShotParams.LaunchAngle.forDistance(distance);
        double velocity = ShotParams.Velocity.forDistance(distance);
        double turretOffset = getAimOffsetFromHeading(turretCenter, target);

        return new TheoreticalLaunchConfiguration(
                turretOffset,
                hoodAngle,
                velocity,
                distance
        );
    }

    public static TheoreticalLaunchConfiguration aimAtTarget(TeamColor team, Pose robotPose, Velocity robotVelocity) {
        Pose target = getTargetPose(team, robotPose);
        Pose turretCenter = getTurretCenter(robotPose);
        double distance = turretCenter.distance(target);

        for (int n = 0; n < MAX_ITERATIONS; n++) {
            double initialTime = ShotParams.Time.forDistance(distance);

            Pose offset = robotVelocity.toVector().times(initialTime).toVector2D().toPose();
            target = target.minus(offset);
            distance = turretCenter.distance(target);
        }

        double hoodAngle = ShotParams.LaunchAngle.forDistance(distance);
        double velocity = ShotParams.Velocity.forDistance(distance);
        double turretOffset = getAimOffsetFromHeading(turretCenter, target);
    }
}
