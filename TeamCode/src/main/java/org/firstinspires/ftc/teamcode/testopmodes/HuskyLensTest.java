package org.firstinspires.ftc.teamcode.testopmodes;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.internal.system.Deadline;

import java.util.concurrent.TimeUnit;

// https://ftc-docs.firstinspires.org/en/latest/devices/huskylens/huskylens.html

@TeleOp(name = "HuskyLensTest", group = "Tele Op")
public class HuskyLensTest extends LinearOpMode {

    private HuskyLens huskyLens;

    @Override
    public void runOpMode() {
        huskyLens = hardwareMap.get(HuskyLens.class, "huskylens");

        // Check communication with device
        if (!huskyLens.knock()) {
            telemetry.addData(">>", "Problem communicating with " + huskyLens.getDeviceName());
        } else {
            telemetry.addData(">>", "Press start to continue");
        }

        // Enter AprilTag Recognition mode
        huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);

        telemetry.update();
        waitForStart();

        // https://wiki.dfrobot.com/HUSKYLENS_V1.0_SKU_SEN0305_SEN0336#target_20
        while(opModeIsActive()) {
            /*
             * A Block represents the outline of a recognized object along with its ID number.
             * Returns an empty array if no objects are seen.
             */
            HuskyLens.Block[] aprilTags = huskyLens.blocks();
            telemetry.addData("AprilTag count:", aprilTags.length);
            for (HuskyLens.Block aprilTag : aprilTags) {
                telemetry.addData("AprilTag Data:", "ID: %d, X: %d, Y: %d", aprilTag.id, aprilTag.x, aprilTag.y);
                /* Top left corner of HuskyLens 320x240 screen represents (0,0)
                 * Z = (real tag size * focal length (pixels)) / apparent tag size (pixels)
                 * focal length = (known test distance * apparent tag size (pixels)) / real tag size
                 * We need to test and calibrate the focal length value for the Huskylens camera
                 * https://www.dfrobot.com/forum/topic/320354
                 * DFRobot forum thread states affective focal length to be 4.6mm and back focal length to be 1.3mm, but this is unverified
                 * Other April tag metadata:
                 *  - blocks[i].width and blocks[i].height   (size of box, in pixels)
                 * - blocks[i].left and blocks[i].top       (edges of box)
                 * - blocks[i].x and blocks[i].y            (center location)
                 * - blocks[i].id                           (Color ID)
                 *
                 * These values have Java type int (integer).
                 */
            }

            telemetry.update();
        }
    }
}