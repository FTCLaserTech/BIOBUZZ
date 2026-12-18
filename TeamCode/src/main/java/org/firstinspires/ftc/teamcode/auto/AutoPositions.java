package org.firstinspires.ftc.teamcode.auto;


import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.helpers.Storage;

public class AutoPositions
{
    // private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose path1Start;
    public final Pose path1StartOPP;
    public final Pose scoringShootingPosition;
    public final Pose cornerPickupPos3;
    public final Pose point6;
    public final Pose point7;
    //public final Pose point9Shoot1;
    //public final Pose point9Shoot2;
    public final Pose point10;
    public final Pose flowerPos1;
    public final Pose flowerPos2;
    public final Pose parkingPosition1;
    public final Pose parkingPosition2;
    public final Pose parkingPosition3;
    public final Pose parkingPosition4;
    public final Pose flowerPosOPP;
    public final Pose flowerPosOPP2;
    public final Pose corner1;
    public final Pose corner2;
    public final Pose pickupFlowerOPP;
    public final Pose pickupFlower;
    public final Pose flowerPath1;
    public final Pose flowerPath2;




    public final Path moveToCornerFromScoringLaunch;
    public final Path moveFromCornerToScoring;
    public final Path reverseForUnderHive; // turn around to reverse to the other side
    public final Path shootOnOppositeSide; // Move to shooting zone on the other side
    public final Path goToOppositeFlower;
    public final Path shootFlower;
    public final Path moveToFlower;
    public final Path shootOnOppositeSide2;
    public final Path park1;
    public final Path park2;
    public final Path waitToShoot;
    public final Path moveFromOPPFlowerToOPPSide;
    public final Path shootOPP;
    public final Path moveToFlowerFromOPP;
    public final Path shootOPPFlower;
    public final Path goToCorner;
    public final Path moveFromCornerToFlower;
    public final Path movefromcornertoscoreOPP;
    public final Path OPPFlower;
    public final Path flower;
    public final Path backupFromOPPFlower;
    public final Path backupFromFlower;



    public AutoPositions(PoseFactory poseFactory)
    {
        /*
        path1Start = poseFactory.of(108, 137.5, 0);
        path1StartOPP = poseFactory.of(109, 10,0);
        path1StartOPP = poseFactory.of(109, 11,0);
        scoringShootingPosition = poseFactory.of(110, 134, 45);
        cornerPickupPos3 = poseFactory.of(131, 137, 0);
        point6 = poseFactory.of(108, 130, 270);
        point7 = poseFactory.of(108, 21, 270);
        point10 = poseFactory.of(85, 10, 90);
        flowerPos1 = poseFactory.of(108, 106, 315);
        flowerPos2 = poseFactory.of(124, 95, 0);
        flowerPosOPP = poseFactory.of(103,18,0);
        flowerPosOPP2 = poseFactory.of(95,20,270);
        parkingPosition1 = poseFactory.of(109,131,90);
        parkingPosition2 = poseFactory.of(127,50,90);
        parkingPosition3 = poseFactory.of(94,33,45);
        parkingPosition4 = poseFactory.of(129,23,0);
        corner1 = poseFactory.of(120,5,0);
        corner2 = poseFactory.of(131,5,0);
        */

        switch(Storage.robotType)
        {
            case THB:
                path1Start = poseFactory.of(36, 6.5, 180);
                path1StartOPP = poseFactory.of(35, 133, 180);
                scoringShootingPosition = poseFactory.of(34, 12, 225);
                cornerPickupPos3 = poseFactory.of(13, 7, 180);
                point6 = poseFactory.of(36, 14, 90);
                point7 = poseFactory.of(36, 123, 90);
                //point9Shoot1 = poseFactory.of(82.0599, 10, 0);
                //point9Shoot2 = poseFactory.of(82.0599, 10, 270);
                point10 = poseFactory.of(59, 134, 270);
                flowerPos1 = poseFactory.of(36, 38, 135);
                flowerPos2 = poseFactory.of(20, 47, 180);
                flowerPosOPP = poseFactory.of(41, 126, 180);
                flowerPosOPP2 = poseFactory.of(49, 120, 90);
                pickupFlowerOPP = poseFactory.of(49, 124, 90);
                pickupFlower = poseFactory.of(20, 48, 180);
                flowerPath1 = poseFactory.of(49, 123, 240);
                flowerPath2 = poseFactory.of(19, 60, 240);
                parkingPosition1 = poseFactory.of(35, 13, 270);
                parkingPosition2 = poseFactory.of(17, 94, 270);
                parkingPosition3 = poseFactory.of(50, 111, 225);
                parkingPosition4 = poseFactory.of(15, 121, 180);
                corner1 = poseFactory.of(24, 136, 180);
                corner2 = poseFactory.of(13, 136, 180);
                break;
            case BIOBUZZ:
            default:
                path1Start = poseFactory.of(36, 6.5, 180);
                path1StartOPP = poseFactory.of(35, 133, 180);
                scoringShootingPosition = poseFactory.of(34, 12, 225);
                cornerPickupPos3 = poseFactory.of(13, 7, 180);
                point6 = poseFactory.of(36, 14, 90);
                point7 = poseFactory.of(36, 123, 90);
                //point9Shoot1 = poseFactory.of(82.0599, 10, 0);
                //point9Shoot2 = poseFactory.of(82.0599, 10, 270);
                point10 = poseFactory.of(59, 134, 270);
                flowerPos1 = poseFactory.of(36, 38, 135);
                flowerPos2 = poseFactory.of(20, 47, 180);
                flowerPosOPP = poseFactory.of(41, 126, 180);
                flowerPosOPP2 = poseFactory.of(49, 120, 90);
                pickupFlowerOPP = poseFactory.of(49, 124, 90);
                pickupFlower = poseFactory.of(20, 48, 180);
                flowerPath1 = poseFactory.of(49, 123, 240);
                flowerPath2 = poseFactory.of(19, 60, 240);
                parkingPosition1 = poseFactory.of(35, 13, 270);
                parkingPosition2 = poseFactory.of(17, 94, 270);
                parkingPosition3 = poseFactory.of(50, 111, 225);
                parkingPosition4 = poseFactory.of(15, 121, 180);
                corner1 = poseFactory.of(24, 136, 180);
                corner2 = poseFactory.of(13, 136, 180);
                break;
        }


        moveToCornerFromScoringLaunch = Paths.path(
                Paths.line(path1Start, cornerPickupPos3).linear(path1Start, cornerPickupPos3));
        moveFromCornerToScoring = Paths.path(
                Paths.line(cornerPickupPos3, scoringShootingPosition).linear(cornerPickupPos3, scoringShootingPosition)); // go back to shoot
        moveToFlower = Paths.path(
                Paths.curve(path1Start, flowerPos1, flowerPos2).linear(path1Start, flowerPos2));
        reverseForUnderHive = Paths.line(scoringShootingPosition, point6).linear(scoringShootingPosition, point6); // turn around to reverse to the other side
        shootOnOppositeSide = Paths.curve(point6, point7,flowerPosOPP2).linear(point6, flowerPosOPP2); // Move to shooting zone on the other side
        goToOppositeFlower = Paths.path(
                Paths.line(point7, flowerPosOPP2).linear(point7, flowerPosOPP2));// turn to flower to pick up
        shootFlower = Paths.line(flowerPos2, scoringShootingPosition).linear(flowerPos2, scoringShootingPosition); // turn back to shoot pollen from the flower
        shootOnOppositeSide2 = Paths.line(flowerPos2, point10).linear(flowerPos2, point10); // turn back to shoot pollen from the flower
        waitToShoot = Paths.path(
                Paths.curve(path1StartOPP, flowerPosOPP, flowerPosOPP2).linear(path1StartOPP, flowerPosOPP2));
        moveFromOPPFlowerToOPPSide = Paths.path(
                Paths.line(flowerPosOPP2, point7).linear(flowerPosOPP2, point7),          // turn to flower to pick up
                Paths.line( point7, point6).linear(point7, point6));// turn to flower to pick up

        shootOPP = Paths.path(
                Paths.line(point6, scoringShootingPosition).linear(point6, scoringShootingPosition));

        moveToFlowerFromOPP = Paths.path(
                Paths.line(flowerPosOPP2, flowerPath1).linear(flowerPosOPP2, flowerPath1),
                Paths.line(flowerPath1,flowerPath2).linear(flowerPath1, flowerPath2),
                Paths.line(flowerPath2,flowerPos2).linear(flowerPath2, flowerPos2));

        shootOPPFlower = Paths.path(
                Paths.line(flowerPosOPP2, point7).linear(flowerPosOPP2, point7));
        goToCorner = Paths.path(
                Paths.curve(flowerPosOPP2, corner1,corner2).linear(flowerPosOPP2, corner2));

        moveFromCornerToFlower = Paths.path(
                Paths.line(corner2, flowerPos2).linear(corner2, flowerPos2));

        movefromcornertoscoreOPP = Paths.path(
                Paths.line(corner2, flowerPosOPP2).linear(corner2, flowerPosOPP2));

        OPPFlower = Paths.path(
                Paths.line(flowerPosOPP2, pickupFlowerOPP).linear(flowerPosOPP2, pickupFlowerOPP));
        backupFromOPPFlower = Paths.path(
                Paths.line(pickupFlowerOPP,flowerPosOPP2).linear(pickupFlowerOPP, flowerPosOPP2));

        flower = Paths.path(
                Paths.line(flowerPos2, pickupFlower).linear(flowerPos2, pickupFlower));

        backupFromFlower = Paths.path(
                Paths.line(pickupFlower, flowerPos2).linear(pickupFlower, flowerPos2));

        park1 = Paths.path(
                Paths.line(scoringShootingPosition, parkingPosition1).linear(scoringShootingPosition, parkingPosition1),
                Paths.line(parkingPosition1, parkingPosition2).linear(parkingPosition1, parkingPosition2));

        park2 = Paths.path(
                Paths.line(flowerPosOPP2,parkingPosition4).linear(flowerPosOPP2, parkingPosition4));

    }
}

