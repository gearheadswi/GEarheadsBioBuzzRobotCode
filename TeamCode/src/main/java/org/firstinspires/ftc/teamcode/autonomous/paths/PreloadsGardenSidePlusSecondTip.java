package org.firstinspires.ftc.teamcode.autonomous.paths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.groups.Groups.*;
import com.pedropathing.ivy.CommandBuilder;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.ShotParams;
import org.firstinspires.ftc.teamcode.ValueStorage;
import org.firstinspires.ftc.teamcode.autonomous.tuning.CommonPoints;
import org.firstinspires.ftc.teamcode.autonomous.tuning.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Brakes;
import org.firstinspires.ftc.teamcode.subsystems.IntakeTransfer;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.AimingCalculator;
import org.firstinspires.ftc.teamcode.utils.TeamColor;

@Autonomous(name = "3) Preloads Garden Side + Second Tip")
public class PreloadsGardenSidePlusSecondTip extends OpMode {
    private PoseFactory poseFactory = PoseFactory.degrees();
    private Follower follower;
    private TeamColor team = TeamColor.RED;
    private CommonPoints commonPoints = new CommonPoints(poseFactory);

    private long prevTimeStamp = 0;

    private Robot robot;
    private IntakeTransfer intakeTransfer;
    private Turret turret;
    private Launcher launcher;
    private Brakes brakes;

    private Command autoSequence;

    private Path toFlower1;
    private Path toShoot1;
    private Path toFlower2;
    private Path toShoot2;
    private Path toPark;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        robot = new Robot(this, team);

        robot.initSubsystems();
        intakeTransfer = robot.intake;
        turret = robot.turret;
        launcher = robot.launcher;
        brakes = robot.brakes;

        buildPaths();
        buildSequence();
        printSetTeam();
        Scheduler.reset();
    }

    private void printSetTeam(){
        telemetry.addData("Set Team", team);
        telemetry.addLine("A to switch team");
        telemetry.update();
    }

    @Override
    public void init_loop(){
        if (gamepad1.aWasPressed() || gamepad2.aWasPressed()){
            team = (team == TeamColor.RED) ? TeamColor.BLUE : TeamColor.RED;
            robot.teamName = team;
            printSetTeam();
            if (team == TeamColor.RED) {
                poseFactory = PoseFactory.degrees();
            } else {
                poseFactory = PoseFactory.degrees().mirrorAroundPoint(70.75, 70.75); // Mirrors around center
            }
            buildPaths();
            buildSequence();
        }
    }

    private void buildSequence(){
        autoSequence = sequential(
                waitMs(1000),
                intakeTransfer.fullAssistedShot,
                waitMs(1000),
                intakeTransfer.intakeArmDownCommand,
                follow(follower, toFlower1),
                parallel(
                        waitMs(1000),
                        sequential(
                                waitMs(100),
                                instant(intakeTransfer::activateIntake),
                                waitMs(300),
                                instant(intakeTransfer::disableintake),
                                waitMs(250),
                                instant(intakeTransfer::reverseIntake),
                                waitMs(10),
                                instant(intakeTransfer::activateIntake),
                                waitMs(100),
                                instant(intakeTransfer::disableintake),
                                waitMs(250),
                                instant(intakeTransfer::activateIntake)
                        )
                ),
                intakeTransfer.intakeArmSlightlyUpCommand,
                parallel(
                        sequential(
                            repeat(sequential(
                                instant(intakeTransfer::reverseIntake),
                                waitMs(10),
                                instant(intakeTransfer::activateIntake),
                                waitMs(100)
                            ), 3),
                            sequential(
                                    waitMs(300),
                                    intakeTransfer.intakeArmUpCommand
                            )
                        ),
                        follow(follower, toShoot1)
                ),
                intakeTransfer.fullAssistedShot,
                parallel(
                        follow(follower, toFlower2),
                        sequential(
                                waitMs(400),
                                intakeTransfer.intakeArmDownCommand
                        )
                ),
                parallel(
                        waitMs(1000),
                        sequential(
                                waitMs(100),
                                instant(intakeTransfer::activateIntake),
                                waitMs(300),
                                instant(intakeTransfer::disableintake),
                                waitMs(250),
                                instant(intakeTransfer::reverseIntake),
                                waitMs(10),
                                instant(intakeTransfer::activateIntake),
                                waitMs(100),
                                instant(intakeTransfer::disableintake),
                                waitMs(250),
                                instant(intakeTransfer::activateIntake)
                        )
                ),
                intakeTransfer.intakeArmSlightlyUpCommand,
                parallel(
                        follow(follower, toShoot2),
                        sequential(
                                waitMs(800),
                                intakeTransfer.intakeArmUpCommand
                        )
                ),
                parallel(
                        waitMs(1000),
                        repeat(sequential(
                                instant(intakeTransfer::reverseIntake),
                                waitMs(10),
                                instant(intakeTransfer::activateIntake),
                                waitMs(100)
                        ), 3)
                ),
                intakeTransfer.fullAssistedShot,
                intakeTransfer.intakeArmUpCommand,
                follow(follower, toPark)
        );
    }

    private void buildPaths(){
        follower.setPose(commonPoints.startGardenShoot);
        commonPoints = new CommonPoints(poseFactory);
        toFlower1 = curve(commonPoints.startGardenShoot,
                    poseFactory.of(42, 38, 0),
                    commonPoints.flowerPickupGarden)
                .linear(commonPoints.startGardenShoot, commonPoints.flowerPickupGarden);
        toShoot1 = curve(commonPoints.flowerPickupGarden,
                poseFactory.of(41.26, 38.9, 0),
                poseFactory.of(9.02, 128.15, 0),
                commonPoints.frontHiveShotLoading)
                .linear(commonPoints.flowerPickupGarden, commonPoints.frontHiveShotLoading);
        toFlower2 = curve(commonPoints.frontHiveShotLoading,
                poseFactory.of(53, 74, 0),
                commonPoints.flowerPickupLoading)
                .linear(commonPoints.frontHiveShotLoading, commonPoints.flowerPickupLoading);
        toShoot2 = line(commonPoints.flowerPickupLoading,
                commonPoints.frontHiveShotLoading)
                .linear(commonPoints.flowerPickupLoading, commonPoints.frontHiveShotLoading);
        toPark = line(commonPoints.frontHiveShotLoading,
                commonPoints.parkTowardsLoading)
                .linear(commonPoints.frontHiveShotLoading, commonPoints.parkTowardsLoading);
    }

    @Override
    public void start(){
        robot.startSequenceAuto();
        Scheduler.schedule(autoSequence);
    }

    @Override
    public void loop() {
        double dt = (System.currentTimeMillis() - prevTimeStamp) / 1000.0;
        prevTimeStamp = System.currentTimeMillis();

        AimingCalculator.TheoreticalLaunchConfiguration aimingConfig = AimingCalculator.aimAtTarget(team, follower.pose());
        double turretAngle = aimingConfig.getTurretAngle();
//        turret.setTurretAimOffset(turretAngle);
        turret.setTurretAimOffset(-87);
        double launcherSpeed = ShotParams.Velocity.forDistance(aimingConfig.getDistance());
        launcher.setTargetSpeed(launcherSpeed - 20);

        intakeTransfer.updateCurrentLimiting();
        intakeTransfer.updateBallCount();
        turret.updateMovement(dt, follower.pose().heading(), 0);

        follower.update();
        Scheduler.execute();
    }

    @Override
    public void stop() {
        ValueStorage.fromAuto = true;
        ValueStorage.auto_pose = follower.pose();
        ValueStorage.autoTeam = team;
    }
}
