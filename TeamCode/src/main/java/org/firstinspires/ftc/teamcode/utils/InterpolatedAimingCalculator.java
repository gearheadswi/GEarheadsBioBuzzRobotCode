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

        Pose newTarget = target;

        for (int n = 0; n < MAX_ITERATIONS; n++) {
            double distance = turretCenter.distance(newTarget);
            double hoodAngle = ShotParams.LaunchAngle.forDistance(distance);
            double time = ShotParams.Time.forAngle(hoodAngle);

            Pose offset = robotVelocity.toVector().times(time).toVector2D().toPose();
            newTarget = target.minus(offset);
        }

        double distance = turretCenter.distance(newTarget);
        double velocity = ShotParams.Velocity.forDistance(distance);
        double hoodAngle = ShotParams.LaunchAngle.forDistance(distance);
        double turretOffset = getAimOffsetFromHeading(turretCenter, target);

        return new TheoreticalLaunchConfiguration(
                turretOffset,
                hoodAngle,
                velocity,
                distance
        );
    }
}
