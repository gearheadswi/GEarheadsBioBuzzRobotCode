package org.firstinspires.ftc.teamcode.testopmodes;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Limelight Test", group = "Test")
public class LimelightTest extends LinearOpMode {

    private Limelight3A limelight;

    @Override
    public void runOpMode() {
        // 1. Initialize from hardwareMap (must match your Robot Configuration name)
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        // 2. Set poll rate and start the camera stream
        limelight.setPollRateHz(100);
        limelight.start();

        telemetry.addData("Status", "Limelight Initialized. Waiting for Start...");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // 3. Grab the latest result frame
            LLResult result = limelight.getLatestResult();

            if (result != null && result.isValid()) {
                telemetry.addData("Connection", "ALIVE & TRACKING");
                telemetry.addData("Pipeline Index", result.getPipelineIndex());
                telemetry.addData("Target X (tx)", result.getTx());
                telemetry.addData("Target Y (ty)", result.getTy());
                telemetry.addData("Data Staleness (ms)", result.getStaleness());
            } else if (result != null) {
                // Camera is powered and sending frames, just doesn't see a target
                telemetry.addData("Connection", "ALIVE (No Target Detected)");
                telemetry.addData("Pipeline Index", result.getPipelineIndex());
                telemetry.addData("Data Staleness (ms)", result.getStaleness());
            } else {
                // Result is null: camera is either still booting (~20s) or unpowered/disconnected
                telemetry.addData("Connection", "OFFLINE / NO DATA");
            }

            telemetry.update();
        }

        limelight.stop();
    }
}