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
    public static void main(String[] args) {

        double yDist = Double.parseDouble(args[0]);
        double xDist = 0;
        if(args[1] != null) xDist = Double.parseDouble(args[1]);
        int id = 0;
        if(args[2] != null) id = Integer.parseInt(args[2]);
        Side side = Side.NULL;
        Alliance alliance = Alliance.NULL;
        double tagYOffset = 12.5;
        Map<Integer, Double> xValues = new HashMap<>();
        xValues.put(30, -6.241641);
        xValues.put(31, -9.991641);
        xValues.put(32, -15.491641);
        xValues.put(33, -19.241641);
        xValues.put(34, -19.241641);
        xValues.put(35, -15.491641);
        xValues.put(36, -9.991641);
        xValues.put(37, -6.241641);
        xValues.put(38, 6.258359);
        xValues.put(39, 10.008359);
        xValues.put(40, 15.508359);
        xValues.put(41, 19.258359);
        xValues.put(42, 19.258359);
        xValues.put(43, 15.508359);
        xValues.put(44, 10.008359);
        xValues.put(45, 6.258359);
        //double[] xValues = {-19.241641, -15.491641, -9.991641, -6.241641, 6.258359, 10.008359, 15.508359, 19.258359}; // from red to blue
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
            double x = xDist + xValues.get(id);
            bot = new Point(x, y);
        }
        if(side == Side.AUDIENCE) {
            // bot is facing towards x = 144
            double y = tagYOffset - yDist;
            double x = -xDist + xValues.get(id);
            bot = new Point(x, y);
        }
        System.out.println("bot x = " + bot.x);
        System.out.println("bot y = " + bot.y);
    }
}
