package org.firstinspires.ftc.teamcode.testopmodes;
import java.util.HashMap;
import java.util.Map;
public class AprilTagCalculationTest {

    enum Alliance {
        BLUE,
        RED,
        NULL
    }
    enum Side {
        AUDIENCE,
        ZERO,
        NULL
    }
    private static final Map<Integer, Double> X_VALUES = Map.ofEntries(
        Map.entry(30, -6.241641),
        Map.entry(31, -9.991641),
        Map.entry(32, -15.491641),
        Map.entry(33, -19.241641),
        Map.entry(34, -19.241641),
        Map.entry(35, -15.491641),
        Map.entry(36, -9.991641),
        Map.entry(37, -6.241641),
        Map.entry(38, 6.258359),
        Map.entry(39, 10.008359),
        Map.entry(40, 15.508359),
        Map.entry(41, 19.258359),
        Map.entry(42, 19.258359),
        Map.entry(43, 15.508359),
        Map.entry(44, 10.008359),
        Map.entry(45, 6.258359)
    );
    public static void main(String[] args) {

        double yDist = Double.parseDouble(args[0]);
        double xDist = 0;
        if(args[1] != null) xDist = Double.parseDouble(args[1]);
        int id = 0;
        if(args[2] != null) id = Integer.parseInt(args[2]);
        Side side = Side.NULL;
        Alliance alliance = Alliance.NULL;
        double tagYOffset = 12.5;
        if(30 <= id && id <= 33) {
            System.out.println("AprilTag on negative red, bot positive");
            side = Side.ZERO;
            alliance = Alliance.RED;
        } else if(34 <= id && id <= 37) {
            System.out.println("AprilTag on positive red, bot negative");
            side = Side.AUDIENCE;
            alliance = Alliance.RED;
        } else if(38 <= id && id <= 41) {
            System.out.println("AprilTag on positive blue, bot negative");
            side = Side.AUDIENCE;
            alliance = Alliance.BLUE;
        } else if(42 <= id && id <= 45) {
            System.out.println("AprilTag on negative blue, bot positive");
            side = Side.ZERO;
            alliance = Alliance.BLUE;
        } else {
            System.out.println("Unknown AprilTag ID");
        }
        // coord system is center of field is 0,0 center
        Point bot = new Point(0, 0);
        if(side == Side.ZERO) {
            // bot is facing towards x = 0
            double y = -tagYOffset + yDist;
            double x = xDist + X_VALUES.get(id);
            bot = new Point(x, y);
        }
        if(side == Side.AUDIENCE) {
            // bot is facing towards x = 144
            double y = tagYOffset - yDist;
            double x = -xDist + X_VALUES.get(id);
            bot = new Point(x, y);
        }
        System.out.println("bot x = " + bot.x);
        System.out.println("bot y = " + bot.y);
    }
}
