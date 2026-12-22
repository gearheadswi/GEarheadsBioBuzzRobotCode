package org.firstinspires.ftc.teamcode.testopmodes;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.autonomous.tuning.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Brakes;
import org.firstinspires.ftc.teamcode.subsystems.IntakeTransfer;
import org.firstinspires.ftc.teamcode.utils.TeamColor;

@TeleOp(name = "Odo Test", group = "Odo")
public class OdoTest extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Follower follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));
        follower.update();

        Brakes brakes = new Brakes(hardwareMap);
        brakes.release();

        waitForStart();
        while (opModeIsActive()) {
            follower.update();

            double driveForce = gamepad1.right_trigger_pressed ? 0.33 : 1;
            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y * driveForce,
                    -gamepad1.left_stick_x * driveForce,
                    -gamepad1.right_stick_x * driveForce,
                    follower.pose().heading()
            );
            follower.manual(powers);

            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData("Rotation (degrees)", Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }
    }

}
