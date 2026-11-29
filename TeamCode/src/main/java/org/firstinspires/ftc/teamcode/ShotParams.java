package org.firstinspires.ftc.teamcode;

import java.util.Map;
import java.util.TreeMap;

/* Sample Usage
    double angle = ShotParams.LaunchAngle.forDistance(xxx);
    int velocity = ShotParams.Velocity.forDistance(xxx);
 */
public final class ShotParams {
    private static final TreeMap<Double, ShotEntry> TABLE = new TreeMap<>();
    private static final TreeMap<Double, ShotEntry> ANGLE_TABLE = new TreeMap<>();
    private ShotParams() {}
    private static final class ShotEntry {
        final double distance;
        final double angle;
        final double time;
        final int velocity;

        ShotEntry(double distance, double angle, int velocity, double time) {
            this.distance = distance;
            this.angle = angle;
            this.velocity = velocity;
            this.time = time;
        }
    }

    static {
        TABLE.put(0.0, new ShotEntry(0, 0.50, 1620,0));
        TABLE.put(43.0, new ShotEntry(43.0, 0.50, 1620, 0));
        TABLE.put(45.5, new ShotEntry(45.5, 0.50, 1630, 0));
        TABLE.put(57.5, new ShotEntry(57.5, 0.50, 1660, 0));
        TABLE.put(1000.0, new ShotEntry(1000, 0.50, 1660, 0));

        for (ShotEntry e : TABLE.values()) {
            double angle = e.angle;
            ANGLE_TABLE.put(angle, e);
        }
    }

    public static final class Velocity {
        private Velocity() {}

        public static int forDistance(double distance) {
            InterpolatedShot s = interpolateDistance(distance);
            return (int) Math.round(s.velocity);
        }
    }

    public static final class LaunchAngle {
        private LaunchAngle() {}

        public static double forDistance(double distance) {
            return interpolateDistance(distance).angle;
        }
    }

    public static final class Time {
        private Time() {}

        public static double forDistance(double distance) {
            return interpolateDistance(distance).time;
        }

        public static double forAngle(double angle) {
            return interpolateAngle(angle).time;
        }
    }

    private static InterpolatedShot interpolateDistance(double distance) {
        if (distance <= TABLE.firstKey()) {
            ShotEntry e = TABLE.firstEntry().getValue();
            return new InterpolatedShot(e.angle, e.velocity, e.time);
        }

        if (distance >= TABLE.lastKey()) {
            ShotEntry e = TABLE.lastEntry().getValue();
            return new InterpolatedShot(e.angle, e.velocity, e.time);
        }

        Map.Entry<Double, ShotEntry> lower = TABLE.floorEntry(distance);
        Map.Entry<Double, ShotEntry> upper = TABLE.ceilingEntry(distance);

        if (lower.getKey().equals(upper.getKey())) {
            ShotEntry e = lower.getValue();
            return new InterpolatedShot(e.angle, e.velocity, e.time);
        }

        ShotEntry lo = lower.getValue();
        ShotEntry hi = upper.getValue();

        double t = (distance - lo.distance) / (hi.distance - lo.distance);

        double interpAngle =
                lo.angle + t * (hi.angle - lo.angle);

        double interpVelocity =
                lo.velocity + t * (hi.velocity - lo.velocity);

        double interpTime =
                lo.time + t * (hi.time - lo.time);

        return new InterpolatedShot(interpAngle, interpVelocity, interpTime);
    }

    private static InterpolatedShot interpolateAngle(double angle) {
        if (angle <= ANGLE_TABLE.firstKey()) {
            ShotEntry e = ANGLE_TABLE.firstEntry().getValue();
            return new InterpolatedShot(e.angle, e.velocity, e.time);
        }

        if (angle >= ANGLE_TABLE.lastKey()) {
            ShotEntry e = ANGLE_TABLE.lastEntry().getValue();
            return new InterpolatedShot(e.angle, e.velocity, e.time);
        }

        Map.Entry<Double, ShotEntry> lower = ANGLE_TABLE.floorEntry(angle);
        Map.Entry<Double, ShotEntry> upper = ANGLE_TABLE.ceilingEntry(angle);

        if (lower.getKey().equals(upper.getKey())) {
            ShotEntry e = lower.getValue();
            return new InterpolatedShot(e.angle, e.velocity, e.time);
        }

        ShotEntry lo = lower.getValue();
        ShotEntry hi = upper.getValue();

        double t = (angle - lo.angle) / (hi.angle - lo.angle);

        double interpAngle =
                lo.angle + t * (hi.angle - lo.angle);

        double interpVelocity =
                lo.velocity + t * (hi.velocity - lo.velocity);

        double interpTime =
                lo.time + t * (hi.time - lo.time);

        return new InterpolatedShot(interpAngle, interpVelocity, interpTime);
    }

    private static final class InterpolatedShot {
        final double angle;
        final double velocity;
        final double time;

        InterpolatedShot(double angle, double velocity, double time) {
            this.angle = angle;
            this.velocity = velocity;
            this.time = time;
        }
    }
}