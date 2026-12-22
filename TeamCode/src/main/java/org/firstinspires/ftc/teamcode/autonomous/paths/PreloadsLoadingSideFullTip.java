package org.firstinspires.ftc.teamcode.autonomous.paths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.repeat;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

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

@Autonomous(name = "6) Preloads Loading Side Full Tip")
public class PreloadsLoadingSideFullTip extends OpMode {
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

    private Path toFlower;
    private Path backFlower;
    private Path returnFlower;
    private Path toLaunch;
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
                turret.setAngleCommand(-85),
                waitMs(7.5 * 1000),
                intakeTransfer.fullAssistedShot,
                waitMs(2000),
                instant(intakeTransfer::disableintake),
                parallel(
                        sequential(
                                waitMs(1000),
                                intakeTransfer.intakeArmDownCommand
                        ),
                        follow(follower, toFlower)
                ),
                parallel(
                        waitMs(3000),
                        sequential(
                                waitMs(250),
                                instant(intakeTransfer::activateIntake),
                                waitMs(500),
                                instant(intakeTransfer::disableintake),
                                waitMs(500),
                                instant(intakeTransfer::reverseIntake),
                                waitMs(10),
                                instant(intakeTransfer::activateIntake),
                                waitMs(100),
                                instant(intakeTransfer::disableintake),
                                waitMs(1000),
                                instant(intakeTransfer::activateIntake)
                        )
                ),
//                instant(intakeTransfer::reverseIntake),
//                waitMs(1000),
//                instant(intakeTransfer::activateIntake),
//                follow(follower, backFlower),
//                waitMs(500),
//                follow(follower, returnFlower),
//                instant(intakeTransfer::reverseIntake),
//                waitMs(1500),
//                instant(intakeTransfer::activateIntake),
                intakeTransfer.intakeArmSlightlyUpCommand,
                parallel(
                        follow(follower, toLaunch),
                        sequential(
                                waitMs(500),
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
                        ), 1)
                ),
                intakeTransfer.fullAssistedShot,
                follow(follower, toPark)
        );
    }

    private void buildPaths(){
        commonPoints = new CommonPoints(poseFactory);
        follower.setPose(commonPoints.startLoadingShoot);
        toFlower = curve(commonPoints.startLoadingShoot,
                poseFactory.of(53, 74, 0),
                commonPoints.flowerPickupLoading)
                .linear(commonPoints.startLoadingShoot, commonPoints.flowerPickupLoading);
        backFlower = line(commonPoints.flowerPickupLoading,
                commonPoints.flowerPickupLoadingIdle)
                .linear(commonPoints.flowerPickupLoading, commonPoints.flowerPickupLoadingIdle);
        returnFlower = line(commonPoints.flowerPickupLoadingIdle,
                commonPoints.flowerPickupLoading)
                .linear(commonPoints.flowerPickupLoadingIdle, commonPoints.flowerPickupLoading);
        toLaunch = line(commonPoints.flowerPickupLoading,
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
        double launcherSpeed = ShotParams.Velocity.forDistance(aimingConfig.getDistance());
        launcher.setTargetSpeed(launcherSpeed - 30);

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
