package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.ShotParams;
import org.firstinspires.ftc.teamcode.ValueStorage;
import org.firstinspires.ftc.teamcode.autonomous.tuning.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Brakes;
import org.firstinspires.ftc.teamcode.subsystems.IntakeTransfer;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.AimingCalculator;
import org.firstinspires.ftc.teamcode.utils.AimingCalculator.TheoreticalLaunchConfiguration;
import org.firstinspires.ftc.teamcode.utils.TeamColor;
import org.firstinspires.ftc.teamcode.utils.control.TurretPIDF;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class Teleop extends OpMode {
    private static final double MAX_BRAKE_SPEED = 3; // In/sec

    private static final PoseFactory poseFactory = PoseFactory.degrees();
    private static final Pose DEFAULT_START_POSE_RED = poseFactory.of(7.1, 102, 270);
    private static final Pose DEFAULT_START_POSE_BLUE = poseFactory.of(134.4, 39.5, 90);

    private static final Pose RELOCALIZE_RED_POSE_1 = poseFactory.of(57.3, 134.1, 0);
    private static final Pose RELOCALIZE_RED_POSE_2 = poseFactory.of(36, 134.1, 180);
    private static final Pose RELOCALIZE_RED_POSE_3 = poseFactory.of(7.1, 57.4, 90);
    private static final Pose RELOCALIZE_RED_POSE_4 = poseFactory.of(7.1, 35.9, 270);

    private static final Pose RELOCALIZE_BLUE_POSE_1 = poseFactory.mirrorAroundPoint(70.75, 70.75)
            .of(57.3, 134.1, 0);
    private static final Pose RELOCALIZE_BLUE_POSE_2 = poseFactory.mirrorAroundPoint(70.75, 70.75)
            .of(36, 134.1, 180);
    private static final Pose RELOCALIZE_BLUE_POSE_3 = poseFactory.mirrorAroundPoint(70.75, 70.75)
            .of(7.1, 57.4, 90);
    private static final Pose RELOCALIZE_BLUE_POSE_4 = poseFactory.mirrorAroundPoint(70.75, 70.75)
            .of(7.1, 35.9, 270);

    private static final TheoreticalLaunchConfiguration DEFAULT_LAUNCH_CONFIG = new TheoreticalLaunchConfiguration(
            0,
            0,
            1070,
            0
    );
    private Robot robot;

    private Follower follower;
    private IntakeTransfer intakeTransfer;
    private Turret turret;
    private Launcher launcher;
    private Brakes brakes;

    private TeamColor team = TeamColor.RED;

    private boolean grabbingFlower = false;
    private boolean aimOverride = false;

    private long prevTimeStamp = 0;

    @Override
    public void init() {
        Scheduler.reset();

        robot = new Robot(this, team);
        robot.initSubsystems();
//        robot.intiSequencesTeleop();

        intakeTransfer = robot.intake;
        turret = robot.turret;
        launcher = robot.launcher;
        brakes = robot.brakes;

        follower = Constants.create(hardwareMap);

        if (ValueStorage.fromAuto) {
            ValueStorage.fromAuto = false;
            team = ValueStorage.autoTeam;
            robot.teamName = team;
            follower.setPose(ValueStorage.auto_pose);
        } else {
            setStartPos();
        }
        printSetTeam();
    }

    private void setStartPos(){
        if (team == TeamColor.RED){
            follower.setPose(DEFAULT_START_POSE_RED);
        } else {
            follower.setPose(DEFAULT_START_POSE_BLUE);
        }
    }

    private void printSetTeam(){
        telemetry.addData("Set Team", team);
        telemetry.addLine("A to switch team");
        telemetry.addLine("Y to reset start pos");
        printPositionInfo();
        telemetry.update();
    }

    private void printPositionInfo(){
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Rotation", follower.pose().heading());
    }

    @Override
    public void init_loop() {
//        Scheduler.execute();
        if (gamepad1.aWasPressed() || gamepad2.aWasPressed()){
            team = (team == TeamColor.RED) ? TeamColor.BLUE : TeamColor.RED;
            robot.teamName = team;
            printSetTeam();
        }
        if (gamepad1.yWasPressed() || gamepad2.yWasPressed()){
            setStartPos();
            telemetry.addData("Set default position for ", team);
            printSetTeam();
            telemetry.update();
        }
    }

    @Override
    public void start() {
        robot.startSequenceTele();
        prevTimeStamp = System.currentTimeMillis();
    }

    @Override
    public void loop() {
        // Positioning
        Pose robotPose = follower.pose();
        Velocity robotVelocity = follower.velocity();
        double dt = (System.currentTimeMillis() - prevTimeStamp) / 1000.0;
        prevTimeStamp = System.currentTimeMillis();

        // DRIVETRAIN
        double driveForce = gamepad1.right_trigger_pressed ? 0.33 : 1;
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * driveForce,
                -gamepad1.left_stick_x * driveForce,
                -gamepad1.right_stick_x * driveForce,
                follower.pose().heading() + ((team == TeamColor.BLUE) ? Math.PI : 0)
        );

        if(
            gamepad1.right_bumper
        ) {
            if (!brakes.isBreaking()){
                brakes.brake();
            }
        } else {
            if (brakes.isBreaking()){
                brakes.release();
            }
        }

//        ManualDrive.driveOrHold(follower, powers);
        if (gamepad1.dpad_down || gamepad2.dpad_down) {
            double power = Math.sin(2 * Math.PI * System.currentTimeMillis() / 1000.0) / 3.0;
            powers = ManualDrive.fieldCentric(
                    power,
                    0,
                    0,
                    follower.pose().heading() + ((team == TeamColor.BLUE) ? Math.PI : 0)
            );
        }
        follower.manual(powers);

        if (gamepad1.psWasPressed()){
            follower.setHeading(team == TeamColor.RED ? 0 : Math.PI);
        }

        // INTAKE/TRANSFER
        if (gamepad2.leftTriggerWasPressed()){
            intakeTransfer.reverseIntake();
        } else if (gamepad2.leftTriggerWasReleased()){
            intakeTransfer.activateIntake();
        }

        if (gamepad1.leftTriggerWasPressed()) {
            intakeTransfer.limitCurrent();
        } else if(gamepad1.leftTriggerWasReleased()) {
            intakeTransfer.unLimitCurrent();
        }

        if (gamepad2.bWasPressed()){
            grabbingFlower = !grabbingFlower;
            if (grabbingFlower){
                intakeTransfer.flowerIntakeArmDown();
            } else {
                intakeTransfer.flowerIntakeArmUp();
            }
        }

        // TURRET/AIMING
        if(gamepad2.yWasPressed()){
            aimOverride = !aimOverride;
        }
        if (aimOverride){
            turret.setTurretAimOffset(DEFAULT_LAUNCH_CONFIG.getTurretAngle());
            launcher.setTargetSpeed(DEFAULT_LAUNCH_CONFIG.getLauncherVelocity());
        } else {
            TheoreticalLaunchConfiguration aimingConfig = AimingCalculator.aimAtTarget(team, robotPose);
            double turretAngle = aimingConfig.getTurretAngle();
            turret.setTurretAimOffset(turretAngle);
            double launcherSpeed = ShotParams.Velocity.forDistance(aimingConfig.getDistance());
//            double launcherSpeed = 1070;
            launcher.setTargetSpeed(launcherSpeed - 30);
            telemetry.addData("Turret target", turretAngle);
            telemetry.addData("Target Distance", aimingConfig.getDistance());
        }

        // RELOCALIZATION POINTS
        if (gamepad2.dpadUpWasPressed() || gamepad2.xWasPressed()){
            Pose newPos = (team == TeamColor.RED) ? RELOCALIZE_RED_POSE_1 : RELOCALIZE_BLUE_POSE_1;
            follower.setPose(newPos);
        }
        if (gamepad2.dpadDownWasPressed()){
            Pose newPos = (team == TeamColor.RED) ? RELOCALIZE_RED_POSE_2 : RELOCALIZE_BLUE_POSE_2;
            follower.setPose(newPos);
        }
        if (gamepad2.dpadLeftWasPressed()){
            Pose newPos = (team == TeamColor.RED) ? RELOCALIZE_RED_POSE_3 : RELOCALIZE_BLUE_POSE_3;
            follower.setPose(newPos);
        }
        if (gamepad2.dpadRightWasPressed()){
            Pose newPos = (team == TeamColor.RED) ? RELOCALIZE_RED_POSE_4 : RELOCALIZE_BLUE_POSE_4;
            follower.setPose(newPos);
        }

        // Update stuff
        turret.updateMovement(dt, Math.toDegrees(robotPose.heading()), Math.toDegrees(robotVelocity.omega));
        intakeTransfer.updateCurrentLimiting();
        intakeTransfer.updateBallCount();
        intakeTransfer.updateBallDetection();
        follower.update();
        Scheduler.execute();

        // Telemetry
        if(intakeTransfer.getBallDetection()){
            telemetry.addData("Status","Robot is full");
        } else {
            telemetry.addData("Status", "Space left");
        }
        telemetry.addData("Ball count", intakeTransfer.getBallCount());
        telemetry.addData("Robot Speed (In/sec)", robotVelocity.toVector().magnitude());
        telemetry.addData("Is Braking?", brakes.isBreaking());
        printPositionInfo();
        telemetry.update();
    }
}