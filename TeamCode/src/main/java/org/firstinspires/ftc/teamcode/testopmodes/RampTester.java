package org.firstinspires.ftc.teamcode.testopmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.IntakeTransfer;

@TeleOp(name = "Ramp Test", group = "Intake")
public class RampTester extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        double current_position_left = 0.975;
        double current_position_right = 0;
        double increment = 0.05;

        Servo flowerServoLeft = hardwareMap.get(Servo.class, "leftRamp");
        Servo flowerServoRight = hardwareMap.get(Servo.class, "rightRamp");

        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.leftBumperWasPressed()) {
                current_position_left -= increment;
                current_position_right += increment;
            }
            if (gamepad1.rightBumperWasPressed()) {
                current_position_left += increment;
                current_position_right -= increment;
            }

            if (gamepad1.aWasPressed()) {
                flowerServoLeft.setPosition(current_position_left);
                flowerServoRight.setPosition(current_position_right);
            }

            telemetry.addData("Current Servo Position Left [0.0-1.0]: ", current_position_left);
            telemetry.addData("Current Servo Position Right [0.0-1.0]: ", current_position_right);
            telemetry.update();
        }
    }

}
