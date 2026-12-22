package org.firstinspires.ftc.teamcode.autonomous.tuning;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.utils.TeamColor;

/**
 * All points are assumed to be on red side by default.
 * Operations can be applied to the factory
 */
public class CommonPoints {
    public CommonPoints(PoseFactory poseFactory){
        startParkTowardsLoading = poseFactory.of(7.1, 130.375, 270);
        startParkTowardsGarden = poseFactory.of(7.1, 83.625, 270);

        startGardenShoot = poseFactory.of(54.8, 7.6, 180);
        startLoadingShoot = poseFactory.of(60.75, 134.2, 0);

        parkTowardsLoading = poseFactory.of(11, 118.7, 270);
        parkTowardsGarden = poseFactory.of(10.8, 95.4, 270);

        flowerPickupLoading = poseFactory.of(46.8, 130, 90);
        flowerPickupLoadingIdle = poseFactory.of(46.8, 115, 90);
        flowerPickupGarden = poseFactory.of(12, 46.4, 180);
        flowerPickupGardenIdle = poseFactory.of(15, 46.4, 180);

        frontHiveShotLoading= poseFactory.of(58.3, 124.6, 0);
        frontHiveShotGarden= poseFactory.of(58.3, 22.4, 180);

        gardenStartPickup= poseFactory.of(24.47, 7.71, 180);
        gardenFullPickup= poseFactory.of(10.5, 7.3, 180);
    }

    // Parking start positions
    public Pose startParkTowardsLoading;
    public Pose startParkTowardsGarden;

    // Shooting start positions
    public Pose startGardenShoot;
    public Pose startLoadingShoot;

    // Park positions
    public Pose parkTowardsLoading;
    public Pose parkTowardsGarden;

    // Flower Pickup
    public Pose flowerPickupLoading;
    public Pose flowerPickupGarden;
    public Pose flowerPickupLoadingIdle;
    public Pose flowerPickupGardenIdle;

    // Front of Hive shooting spots
    public Pose frontHiveShotLoading;
    public Pose frontHiveShotGarden;

    // Garden Pickup Points
    public Pose gardenStartPickup;
    public Pose gardenFullPickup;
}
