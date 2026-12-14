package org.firstinspires.ftc.teamcode;

import java.util.Map;
import java.util.TreeMap;

/* Sample Usage
    double angle = ShotParams.LaunchAngle.forDistance(xxx);
    int velocity = ShotParams.Velocity.forDistance(xxx);
 */
public final class ShotParams {
    private static final TreeMap<Double, ShotEntry> TABLE = new TreeMap<>();
    private ShotParams() {}
    private static final class ShotEntry {
        final double distance;
        final double angle;
        final int velocity;

        ShotEntry(double distance, double angle, int velocity) {
            this.distance = distance;
            this.angle = angle;
            this.velocity = velocity;
        }
    }

    static {
//        TABLE.put(0.0, new ShotEntry(0, 0.50, 1620));
//        TABLE.put(43.0, new ShotEntry(43.0, 0.50, 1620));
//        TABLE.put(45.5, new ShotEntry(45.5, 0.50, 1630));
//        TABLE.put(57.5, new ShotEntry(57.5, 0.50, 1660));
//        TABLE.put(1000.0, new ShotEntry(1000, 0.50, 1660));

//        TABLE.put(0.0, new ShotEntry(0, 0.50, 1090));
//        TABLE.put(29.0, new ShotEntry(29, 0.50, 1090));
//        TABLE.put(41.0, new ShotEntry(41, 0.50, 1070));
//        TABLE.put(42.0, new ShotEntry(42, 0.50, 1060));
//        TABLE.put(44.5, new ShotEntry(44.5, 0.50, 1050));
//        TABLE.put(46.0, new ShotEntry(46.0, 0.50, 1050));
//        TABLE.put(50.0, new ShotEntry(50, 0.50, 1080));
//        TABLE.put(58.0, new ShotEntry(58, 0.50, 1090));
//        TABLE.put(68.0, new ShotEntry(68, 0.50, 1130));
//        TABLE.put(999.0, new ShotEntry(999, 0.50, 1130));

        TABLE.put(0.0, new ShotEntry(0, 0.50, 1040));
        TABLE.put(60.0, new ShotEntry(60, 0.50, 1080));
        TABLE.put(999.0, new ShotEntry(999, 0.50, 1080));
    }

    public static final class Velocity {
        private Velocity() {}

        public static int forDistance(double distance) {
            InterpolatedShot s = interpolate(distance);
            return (int) Math.round(s.velocity);
        }
    }

    public static final class LaunchAngle {
        private LaunchAngle() {}

        public static double forDistance(double distance) {
            return interpolate(distance).angle;
        }
    }
    private static InterpolatedShot interpolate(double distance) {

        if (distance <= TABLE.firstKey()) {
            ShotEntry e = TABLE.firstEntry().getValue();
            return new InterpolatedShot(e.angle, e.velocity);
        }

        if (distance >= TABLE.lastKey()) {
            ShotEntry e = TABLE.lastEntry().getValue();
            return new InterpolatedShot(e.angle, e.velocity);
        }

        Map.Entry<Double, ShotEntry> lower = TABLE.floorEntry(distance);
        Map.Entry<Double, ShotEntry> upper = TABLE.ceilingEntry(distance);

        if (lower.getKey().equals(upper.getKey())) {
            ShotEntry e = lower.getValue();
            return new InterpolatedShot(e.angle, e.velocity);
        }

        ShotEntry lo = lower.getValue();
        ShotEntry hi = upper.getValue();

        double t = (distance - lo.distance) / (hi.distance - lo.distance);

        double interpAngle =
                lo.angle + t * (hi.angle - lo.angle);

        double interpVelocity =
                lo.velocity + t * (hi.velocity - lo.velocity);

        return new InterpolatedShot(interpAngle, interpVelocity);
    }

    private static final class InterpolatedShot {
        final double angle;
        final double velocity;

        InterpolatedShot(double angle, double velocity) {
            this.angle = angle;
            this.velocity = velocity;
        }
    }
}