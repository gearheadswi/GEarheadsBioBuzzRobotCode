package org.firstinspires.ftc.teamcode.autonomous.paths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.ValueStorage;
import org.firstinspires.ftc.teamcode.autonomous.tuning.CommonPoints;
import org.firstinspires.ftc.teamcode.autonomous.tuning.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Brakes;
import org.firstinspires.ftc.teamcode.subsystems.IntakeTransfer;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.TeamColor;

@Disabled
@Autonomous(name = "4) Preloads Garden Side + Second Tip + Extra")
public class PreloadsGardenSidePlusSecondTipPlusExtra extends OpMode {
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
    private Path toGarden;
    private Path toGardenPickup;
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
                intakeTransfer.intakeArmDownCommand,
//                intakeTransfer.shootCommand,
                follow(follower, toFlower1),
                intakeTransfer.waitUntilFullCommand,
                intakeTransfer.intakeArmSlightlyUpCommand,
                parallel(
                        sequential(
                                waitMs(1500),
                                intakeTransfer.intakeArmUpCommand
                        ),
                        follow(follower, toShoot1)
                ),
                intakeTransfer.intakeArmDownCommand,
//                intakeTransfer.shootCommand,
                follow(follower, toFlower2),
                intakeTransfer.waitUntilFullCommand,
                intakeTransfer.intakeArmSlightlyUpCommand,
//                intakeTransfer.shootCommand,
                parallel(
                        sequential(
                                waitMs(1500),
                                intakeTransfer.intakeArmUpCommand
                        ),
                        follow(follower, toGarden)
                ),
                follow(follower, toGardenPickup),
                waitMs(200),
                follow(follower, toShoot2),
//                intakeTransfer.shootCommand,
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
                poseFactory.of(18, 102, 0),
                commonPoints.frontHiveShotLoading)
                .linear(commonPoints.flowerPickupGarden, commonPoints.frontHiveShotLoading);
        toFlower2 = curve(commonPoints.frontHiveShotLoading,
                poseFactory.of(44, 103, 0),
                commonPoints.flowerPickupLoading)
                .linear(commonPoints.frontHiveShotLoading, commonPoints.flowerPickupLoading);
        toGarden = curve(commonPoints.flowerPickupLoading,
                poseFactory.of(16.79, 111.95, 0),
                commonPoints.gardenStartPickup)
                .linear(commonPoints.flowerPickupLoading, commonPoints.gardenStartPickup);
        toGardenPickup = line(commonPoints.gardenStartPickup,
                commonPoints.gardenFullPickup)
                .linear(commonPoints.gardenStartPickup, commonPoints.gardenFullPickup);
        toShoot2 = line(commonPoints.gardenFullPickup,
                commonPoints.frontHiveShotGarden)
                .linear(commonPoints.gardenFullPickup, commonPoints.frontHiveShotGarden);
        toPark = curve(commonPoints.frontHiveShotGarden,
                poseFactory.of(8.19, 21.83, 0),
                poseFactory.of(62.48, 125.66, 0),
                commonPoints.parkTowardsLoading)
                .linear(commonPoints.frontHiveShotGarden, commonPoints.parkTowardsLoading);
    }

    @Override
    public void start(){
        robot.startSequenceAuto();
        Scheduler.schedule(autoSequence);
        launcher.setTargetSpeed(1620);
        turret.setTurretAimOffset(-270);
    }

    @Override
    public void loop() {
        double dt = (System.currentTimeMillis() - prevTimeStamp) / 1000.0;
        prevTimeStamp = System.currentTimeMillis();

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
