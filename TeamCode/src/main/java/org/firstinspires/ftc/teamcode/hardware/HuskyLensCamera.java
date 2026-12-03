package org.firstinspires.ftc.teamcode.hardware;

import android.hardware.Sensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class HuskyLensCamera {
    //Initiate Husky Lens
    //Get April tag data - count, id, and position
    //Return these values
    private HuskyLens huskyLens;
    public HuskyLensCamera(HuskyLens huskyLens) {this.huskyLens = huskyLens;}

}
