package org.firstinspires.ftc.teamcode.testopmodes;

import org.firstinspires.ftc.teamcode.hardware.HuskyLensCamera;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import java.util.Map;
import java.util.HashMap;

// https://ftc-docs.firstinspires.org/en/latest/devices/huskylens/huskylens.html

@TeleOp(name = "HuskyLensTest", group = "Tele Op")
public class HuskyLensTest extends LinearOpMode {

    private HuskyLens huskyLens;
    private HuskyLensCamera camera;
    public double realAprilTagSideLength = 650; // In pixels currently, measured at 3.25 inches on the black border - HuskyLens screen approx 200 PPI
    double focalLengthPx = 300; // this is a guess that needs to be tested and calibrated
     public void calibrateFocalLength(HuskyLens.Block[] aprilTags) {
        // Edge detection: one press = one step
        if (gamepad1.dpad_up)    focalLengthPx += 1;
        if (gamepad1.dpad_down)  focalLengthPx -= 1;
        if (gamepad1.dpad_right) focalLengthPx += 10;
        if (gamepad1.dpad_left)  focalLengthPx -= 10;
        focalLengthPx = Math.max(1, focalLengthPx);

        telemetry.addData("Focal length (px)", "%.1f", focalLengthPx);

        if (aprilTags.length > 0) {
            HuskyLens.Block tag = aprilTags[0];
            telemetry.addData("Tag width (px)", tag.width);
            telemetry.addData("Estimated Z (in)", "%.2f", (realAprilTagSideLength * focalLengthPx) / tag.width);
        }
    }
    private final Map<Integer, Double> aprilTagZ = new HashMap<>(); // tag ID -> Z (inches)

    /** Finds and stores Z for every visible tag */
    public void findTagZValues(HuskyLens.Block[] aprilTags) {
        aprilTagZ.clear(); // only tags seen this frame stay in the map
        for (HuskyLens.Block tag : aprilTags) {
            if (tag.width > 0) { // avoid divide-by-zero
                aprilTagZ.put(tag.id, (realAprilTagSideLength * focalLengthPx) / tag.width);
            }
        }
    }

    @Override
    public void runOpMode() {
        huskyLens = hardwareMap.get(HuskyLens.class, "huskylens");
        camera = new HuskyLensCamera(huskyLens);

        camera.checkHuskyLensCamera(telemetry);
        // Enter AprilTag Recognition mode
        huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);

        telemetry.update();
        waitForStart();

        while(opModeIsActive()) {
            /*
             * A Block represents the outline of a recognized object along with its ID number.
             * Returns an empty array if no objects are seen.
             */
            HuskyLens.Block[] aprilTags = huskyLens.blocks();
            findTagZValues(aprilTags);
            calibrateFocalLength(aprilTags);
            telemetry.addData("AprilTag count:", aprilTags.length);
            for (HuskyLens.Block aprilTag : aprilTags) {
                telemetry.addData("AprilTag Data:", "ID: %d, X: %d, Y: %d", aprilTag.id, aprilTag.x, aprilTag.y);
                Double z = aprilTagZ.get(aprilTag.id);
                if (z != null) telemetry.addData("Tag " + aprilTag.id + " Z (in)", "%.2f", z);
                /* Top left corner of HuskyLens 320x240 screen represents (0,0)
                 * Z = (real tag size * focal length (pixels)) / apparent tag size (pixels)
                 * focal length = (known test distance * apparent tag size (pixels)) / real tag size
                 * We need to test and calibrate the focal length value for the Huskylens camera
                 * https://www.dfrobot.com/forum/topic/320354
                 * DFRobot forum thread states effective focal length to be 4.6mm and back focal length to be 1.3mm, but this is unverified
                 * Other April tag metadata (all int type):
                 *  - blocks[i].width and blocks[i].height   (size of box, in pixels)
                 * - blocks[i].left and blocks[i].top       (edges of box)
                 * - blocks[i].x and blocks[i].y            (center location)
                 * - blocks[i].id                           (Color ID)
                 */
            }

            telemetry.update();
        }
    }
}