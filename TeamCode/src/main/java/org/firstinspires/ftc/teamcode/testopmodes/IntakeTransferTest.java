package org.firstinspires.ftc.teamcode.testopmodes;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.IntakeTransfer;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;

@TeleOp(name = "Intake/Transfer Test", group = "Tele Op")
public class IntakeTransferTest extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        IntakeTransfer intakeTransfer = new IntakeTransfer(hardwareMap);
        Launcher launcher = new Launcher(hardwareMap);

        Scheduler.reset();

        waitForStart();

        intakeTransfer.block();
        launcher.setTargetSpeed(1000);
        launcher.launchOn();

        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) {
                intakeTransfer.activateIntake();
            }
            if (gamepad1.bWasPressed()) {
                intakeTransfer.reverseIntake();
            }
            if (gamepad1.xWasPressed()) {
                intakeTransfer.flowerIntakeArmUp();
            }
            if (gamepad1.yWasPressed()) {
                intakeTransfer.flowerIntakeArmDown();
            }
            if (gamepad1.left_trigger_pressed) {
                Scheduler.schedule(intakeTransfer.fullAssistedShot);
            }

            intakeTransfer.updateBallCount();

            intakeTransfer.updateCurrentLimiting();

            Scheduler.execute();

            telemetry.addData("Distance", intakeTransfer.getCurrentDistance());
            telemetry.addData("Ball Count:", intakeTransfer.getBallCount());
            telemetry.update();
        }
    }

}
