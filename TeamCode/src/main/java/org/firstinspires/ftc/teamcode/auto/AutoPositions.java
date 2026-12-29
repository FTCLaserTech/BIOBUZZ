package org.firstinspires.ftc.teamcode.auto;


import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.helpers.Storage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class AutoPositions
{
    // private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose firstShotStart;
    public final Pose secondShotStart;
    public final Pose cornerParkStart;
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
    public final Pose parkingPositionOPP1;
    public final Pose parkingPositionOPP2;
    public final Pose flowerPosOPP;
    public final Pose flowerPosOPP2;
    public final Pose corner1;
    public final Pose corner2;
    public final Pose pickupFlowerOPP;
    public final Pose pickupFlower;
    public final Pose flowerPath1;
    public final Pose flowerPath2;




    public static Path moveToCornerFromScoringLaunch;
    public static Path moveFromCornerToScoring;
    public static Path reverseForUnderHive; // turn around to reverse to the other side
    public static Path shootOnOppositeSide; // Move to shooting zone on the other side
    public static Path goToOppositeFlower;
    public static Path shootFlower;
    public static Path moveToFlower;
    public static Path shootOnOppositeSide2;
    public static Path park1;
    public static Path park2;
    public static Path parkCorner;
    public static Path waitToShoot;
    public static Path moveFromOPPFlowerToOPPSide;
    public static Path shootOPP;
    public static Path moveToFlowerFromOPP;
    public static Path shootOPPFlower;
    public static Path goToCorner;
    public static Path moveFromCornerToFlower;
    public static Path movefromcornertoscoreOPP;
    public static Path OPPFlower;
    public static Path flower;
    public static Path backupFromOPPFlower;
    public static Path backupFromFlower;



    public AutoPositions(PoseFactory poseFactory)
    {
        switch(Storage.robotType)
        {
            case THB:
                firstShotStart = poseFactory.of(36, 6.5, 180);
                secondShotStart = poseFactory.of(35, 133, 180);
                cornerParkStart = poseFactory.of(12, 134, 90);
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
                parkingPositionOPP1 = poseFactory.of(50, 111, 225);
                parkingPositionOPP2 = poseFactory.of(12, 120, 90);
                corner1 = poseFactory.of(24, 136, 180);
                corner2 = poseFactory.of(13, 136, 180);
                break;
            case BIOBUZZ:
            default:
                firstShotStart = poseFactory.of(36, 6.5, 180);
                secondShotStart = poseFactory.of(35, 138, 180);
                cornerParkStart = poseFactory.of(12, 134, 90);
                scoringShootingPosition = poseFactory.of(34, 12, 225);
                cornerPickupPos3 = poseFactory.of(13, 7, 180);
                point6 = poseFactory.of(36, 14, 90);
                point7 = poseFactory.of(36, 123, 90);
                point10 = poseFactory.of(59, 134, 270);
                flowerPos1 = poseFactory.of(36, 38, 135);
                flowerPos2 = poseFactory.of(30, 50, 180);
                flowerPosOPP = poseFactory.of(41, 126, 180);
                flowerPosOPP2 = poseFactory.of(50, 120, 90);
                pickupFlowerOPP = poseFactory.of(50, 127, 90);
                pickupFlower = poseFactory.of(18, 50, 180);
                flowerPath1 = poseFactory.of(49, 123, 240);
                flowerPath2 = poseFactory.of(19, 60, 240);
                parkingPosition1 = poseFactory.of(35, 13, 270);
                parkingPosition2 = poseFactory.of(17, 94, 270);
                parkingPositionOPP1 = poseFactory.of(50, 111, 225);
                parkingPositionOPP2 = poseFactory.of(12, 120, 90);
                corner1 = poseFactory.of(24, 136, 180);
                corner2 = poseFactory.of(13, 136, 180);
                break;
        }


        moveToCornerFromScoringLaunch = Paths.path(
                Paths.line(firstShotStart, cornerPickupPos3).linear(firstShotStart, cornerPickupPos3)).with(Constants.foresightConfig.maxPathSpeed.at(0.3));
        moveFromCornerToScoring = Paths.path(
                Paths.line(cornerPickupPos3, scoringShootingPosition).linear(cornerPickupPos3, scoringShootingPosition)); // go back to shoot
        moveToFlower = Paths.path(
                Paths.curve(firstShotStart, flowerPos1, flowerPos2).linear(firstShotStart, flowerPos2));
        reverseForUnderHive = Paths.line(scoringShootingPosition, point6).linear(scoringShootingPosition, point6); // turn around to reverse to the other side
        shootOnOppositeSide = Paths.curve(point6, point7,flowerPosOPP2).linear(point6, flowerPosOPP2); // Move to shooting zone on the other side
        goToOppositeFlower = Paths.path(
                Paths.line(point7, flowerPosOPP2).linear(point7, flowerPosOPP2));// turn to flower to pick up
        shootFlower = Paths.line(flowerPos2, scoringShootingPosition).linear(flowerPos2, scoringShootingPosition); // turn back to shoot pollen from the flower
        shootOnOppositeSide2 = Paths.line(flowerPos2, point10).linear(flowerPos2, point10); // turn back to shoot pollen from the flower
        waitToShoot = Paths.path(
                Paths.curve(secondShotStart, flowerPosOPP, flowerPosOPP2).linear(secondShotStart, flowerPosOPP2));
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
                Paths.line(flowerPosOPP2, parkingPositionOPP2).linear(flowerPosOPP2, parkingPositionOPP2));

        parkCorner = Paths.path(
                Paths.line(cornerParkStart, parkingPositionOPP2).linear(cornerParkStart, parkingPositionOPP2));
    }
}

