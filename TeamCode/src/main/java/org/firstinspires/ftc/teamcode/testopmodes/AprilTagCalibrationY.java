/*
Copyright (c) 2024 Limelight Vision

All rights reserved.

Redistribution and use in source and binary forms, with or without modification,
are permitted (subject to the limitations in the disclaimer below) provided that
the following conditions are met:

Redistributions of source code must retain the above copyright notice, this list
of conditions and the following disclaimer.

Redistributions in binary form must reproduce the above copyright notice, this
list of conditions and the following disclaimer in the documentation and/or
other materials provided with the distribution.

Neither the name of FIRST nor the names of its contributors may be used to
endorse or promote products derived from this software without specific prior
written permission.

NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
"AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR
TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/
package org.firstinspires.ftc.teamcode.testopmodes;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import java.util.List;

/*
 * This OpMode illustrates how to use the Limelight3A Vision Sensor.
 *
 * @see <a href="https://limelightvision.io/">Limelight</a>
 *
 * Notes on configuration:
 *
 *   The device presents itself, when plugged into a USB port on a Control Hub as an ethernet
 *   interface.  A DHCP server running on the Limelight automatically assigns the Control Hub an
 *   ip address for the new ethernet interface.
 *
 *   Since the Limelight is plugged into a USB port, it will be listed on the top level configuration
 *   activity along with the Control Hub Portal and other USB devices such as webcams.  Typically
 *   serial numbers are displayed below the device's names.  In the case of the Limelight device, the
 *   Control Hub's assigned ip address for that ethernet interface is used as the "serial number".
 *
 *   Tapping the Limelight's name, transitions to a new screen where the user can rename the Limelight
 *   and specify the Limelight's ip address.  Users should take care not to confuse the ip address of
 *   the Limelight itself, which can be configured through the Limelight settings page via a web browser,
 *   and the ip address the Limelight device assigned the Control Hub and which is displayed in small text
 *   below the name of the Limelight on the top level configuration screen.
 */
@TeleOp(name = "[USE] Sensor: Limelight3A - AprilTag Calibration Y", group = "Sensor")
public class AprilTagCalibrationY extends LinearOpMode {

    private Limelight3A limelight;

    public static double mToIn(double m) {
        return m / 0.0254;
    }
    public static double inToM(double in) {
        return in * 0.0254;
    }

    @Override
    public void runOpMode()
    {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        telemetry.setMsTransmissionInterval(11);

        limelight.pipelineSwitch(3); // AprilTag detection pipeline

        /*
         * Starts polling for data.  If you neglect to call start(), getLatestResult() will return null.
         */
        limelight.start();

        telemetry.addData(">", "Robot Ready.  Press Play.");
        telemetry.update();

        waitForStart();
        while (opModeIsActive()) {
            LLStatus status = limelight.getStatus();
            /*telemetry.addData("Name", "%s",
                    status.getName());
            telemetry.addData("LL", "Temp: %.1fC, CPU: %.1f%%, FPS: %d",
                    status.getTemp(), status.getCpu(),(int)status.getFps());
            telemetry.addData("Pipeline", "Index: %d, Type: %s",
                    status.getPipelineIndex(), status.getPipelineType());*/

            LLResult result = limelight.getLatestResult();
            if (result.isValid()) {
                // Access general information
                double captureLatency = result.getCaptureLatency();
                double targetingLatency = result.getTargetingLatency();
                double parseLatency = result.getParseLatency();
                /*telemetry.addData("LL Latency", captureLatency + targetingLatency);
                telemetry.addData("Parse Latency", parseLatency);
                telemetry.addData("PythonOutput", java.util.Arrays.toString(result.getPythonOutput()));

                telemetry.addData("tx", result.getTx());
                telemetry.addData("txnc", result.getTxNC());
                telemetry.addData("ty", result.getTy());
                telemetry.addData("tync", result.getTyNC());*/

                // Access fiducial results
                List<LLResultTypes.FiducialResult> fiducialResults = result.getFiducialResults();
                for (LLResultTypes.FiducialResult fr : fiducialResults) {
                    if(fr.getFiducialId() == 38) {
                        telemetry.addData("Fiducial", "ID: %d, Family: %s, X: %.2f, Y: %.2f", fr.getFiducialId(), fr.getFamily(), fr.getTargetXDegrees(), fr.getTargetYDegrees());
                        Pose3D botpose = fr.getTargetPoseRobotSpace(); // already accounts for Limelight mounting via the dashboard config
                        telemetry.addData("Relative Location", botpose);
                        telemetry.addData("Orientation", botpose.getOrientation());
                        double roll = botpose.getOrientation().getRoll(AngleUnit.RADIANS);
                        double yPos = botpose.getPosition().y;
                        double xPos = botpose.getPosition().x; // may need to change to z if the axis is off
                        double zPos = botpose.getPosition().z;
                        telemetry.addData("X pos of robot: ", xPos);
                        // Fulcrum is the origin! Increasing Y is going away from the fulcrum!
                        telemetry.addData("Roll: ", roll);
                        telemetry.addData("Y: ", yPos);
                        final double LEVER_LENGTH_X = 14.269059; // inches
                        final double LEVER_LENGTH_Y = 1.498168; // inches
                        double tagXOffset = LEVER_LENGTH_X * Math.cos(roll) + LEVER_LENGTH_Y * Math.sin(roll);
                        double tagYOffset = LEVER_LENGTH_X * Math.sin(roll) - LEVER_LENGTH_Y * Math.cos(roll);
                        telemetry.addData("Raw x", mToIn(xPos));
                        telemetry.addData("Raw y", mToIn(yPos));
                        telemetry.addData("Raw z", mToIn(zPos));
                        telemetry.addData("tag x offset", tagXOffset);
                        telemetry.addData("tag y offset", tagYOffset);
                        /*telemetry.addData("Lever y offset", mToIn(tagYOffset));
                        telemetry.addData("Measured yPos", mToIn(yPos));
                        telemetry.addData("Actual y pos: ", mToIn(yPos + tagYOffset));*/
                        //telemetry.addData("Notes", "The AprilTag is read as being at " + yPos + "\nbut its distance from the origin must be " + tagYOffset + "\nso the robot's actual Y distance from the origin is " + (yPos + tagYOffset));
                    }
                }

            } else {
                telemetry.addData("Limelight", "No data available\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n\n");
            }

            telemetry.update();
        }

        limelight.stop();
    }
}
