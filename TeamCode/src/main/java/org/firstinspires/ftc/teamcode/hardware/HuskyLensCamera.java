package org.firstinspires.ftc.teamcode.hardware;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import com.qualcomm.hardware.dfrobot.HuskyLens;

public class HuskyLensCamera {
    private HuskyLens huskyLens;
    public HuskyLensCamera(HuskyLens huskyLens) {this.huskyLens = huskyLens;}

    public void checkHuskyLensCamera(Telemetry telemetry) {
        // Check communication with device
        if (!huskyLens.knock()) {
            telemetry.addData(">>", "Problem communicating with " + huskyLens.getDeviceName());
        } else {
            telemetry.addData(">>", "Press start to continue");
        }
    }
}