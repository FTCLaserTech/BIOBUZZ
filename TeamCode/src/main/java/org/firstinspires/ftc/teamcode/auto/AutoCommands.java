package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.CameraFunctions;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.helpers.Storage;

public class AutoCommands
{
    public static double launcherAutoSpeed = 2180;
    public enum HiveSide {FIRSTTILT, SECONDTILT};
    public enum HiveUpDown {UP, DOWN};
    public static HiveUpDown nextCommand(HiveSide hiveSide, CameraFunctions.HivePosition actualHivePosition, Command hiveUp, Command hiveDown)
    {
        if(Storage.teamColor == Robot.TeamColor.BLUE)
        {
            CameraFunctions.HivePosition desiredHivePosition = (hiveSide == HiveSide.FIRSTTILT) ? CameraFunctions.HivePosition.SCORING : CameraFunctions.HivePosition.AUDIENCE;
            if (actualHivePosition == desiredHivePosition)
            {
                schedule(hiveUp);
                return(HiveUpDown.UP);
            }
            else
            {
                schedule(hiveDown);
                return(HiveUpDown.DOWN);
            }
        }
        else
        {
            CameraFunctions.HivePosition desiredHivePosition = (hiveSide == HiveSide.FIRSTTILT) ? CameraFunctions.HivePosition.AUDIENCE : CameraFunctions.HivePosition.SCORING;
            if (actualHivePosition == desiredHivePosition)
            {
                schedule(hiveUp);
                return(HiveUpDown.UP);
            }
            else
            {
                schedule(hiveDown);
                return(HiveUpDown.DOWN);
            }
        }

    }

    public static Command waitForHivePosition(CameraFunctions cameraFunctions, Robot.TeamColor teamColor, CameraFunctions.HivePosition hivePosition)
    {
        return Command.build()
                //.setStart(() -> pid.setTarget(target))
                //.setExecute(() -> cameraFunctions.checkHivePosition(teamColor))
                .setDone(() -> cameraFunctions.checkHivePosition(teamColor) == hivePosition);
                //.setEnd(endCondition -> armMotor.setPower(0))
                //.requiring(cameraFunctions);
    }

    public static Command waitForPartnerFirstShot(CameraFunctions cameraFunctions, Robot.TeamColor teamColor, double waitTimeMs)
    {
        CameraFunctions.HivePosition hivePosition = CameraFunctions.HivePosition.AUDIENCE;
        if(teamColor == Robot.TeamColor.BLUE)
            hivePosition = CameraFunctions.HivePosition.SCORING;
        Command command = race(
                //waitMs(10000),
                waitMs(waitTimeMs),
                waitForHivePosition(cameraFunctions, teamColor, hivePosition)
        );
        return(command);
    }

    public static Command waitForPartnerSecondShot(CameraFunctions cameraFunctions, Robot.TeamColor teamColor, double waitTimeMs)
    {
        CameraFunctions.HivePosition hivePosition = CameraFunctions.HivePosition.SCORING;
        if(teamColor == Robot.TeamColor.BLUE)
            hivePosition = CameraFunctions.HivePosition.AUDIENCE;
        Command command = race(
                //waitMs(10000),
                waitMs(waitTimeMs),
                waitForHivePosition(cameraFunctions, teamColor, hivePosition)
        );
        return(command);
    }

    public static Command setUpandWaitForPartnerSecondShot(Follower follower, Robot robot, CameraFunctions cameraFunctions, Robot.TeamColor teamColor, double waitTimeMs)
    {
        Command command = sequential(
                follow(follower, AutoPositions.waitToShoot),
                waitForPartnerSecondShot(cameraFunctions, teamColor, waitTimeMs)
        );
        return(command);
    }

    public static Command firstSequenceScoring(Follower follower, Robot robot)
    {
        Command command = sequential(
                follow(follower, AutoPositions.shootFlower),
                waitMs(1500),
                instant(() -> robot.ballsIntake()),
                waitMs(500),
                instant(() -> robot.ballsShoot()),
                waitMs(1500),
                instant(() -> robot.ballsIntake()),
                follow(follower, AutoPositions.moveToCornerFromScoringLaunch),
                waitMs(2000),
                instant(() -> robot.ballsStop()),
                follow(follower, AutoPositions.moveFromCornerToScoring)
        );
        return(command);
    }

    public static Command shoot2_FirstSide(Follower follower, Robot robot)
    {
        Command command = sequential(
                instant(() -> robot.ballsShoot()),
                waitMs(1500),
                instant(() -> robot.ballsStop()),
                follow(follower, AutoPositions.moveToFlower),
                instant(() -> robot.flowerDown()),
                follow(follower, AutoPositions.flower),
                instant(() -> robot.ballsIntake()),
                waitMs(2500),
                instant(() -> robot.ballsStop()),
                follow(follower, AutoPositions.backupFromFlower),
                instant(() -> robot.flowerUP())
        );
        return(command);
    }

    public static Command shoot3_FirstSide(Follower follower, Robot robot)
    {
        Command command = sequential(
                follow(follower, AutoPositions.shootFlower),
                instant(() -> robot.ballsShoot()),
                //extras.IntakeForward,
                waitMs(1500),
                instant(() -> robot.ballsStop()),
                follow(follower, AutoPositions.park1)
        );
        return(command);
    }

    public static Command shoot_SecondSide(Follower follower, Robot robot)
    {
        Command command = sequential(
                //waitMs(2000),
                instant(() -> robot.ballsShoot()),
                waitMs(1500),
                instant(() -> robot.ballsStop()),
                //instant(() -> robot.flowerDown()),
                waitMs(500),
                follow(follower, AutoPositions.OPPFlower),
                instant(() -> robot.ballsShoot()),
                waitMs(2500),
                instant(() -> robot.ballsStop()),
                follow(follower, AutoPositions.backupFromOPPFlower),
                instant(() -> robot.flowerUP()),
                follow(follower, AutoPositions.park2)
        );
        return(command);
    }

    public static Command underHive(Follower follower, Robot robot)
    {
        Command command = sequential(
                follow(follower, AutoPositions.reverseForUnderHive),
                instant(() -> robot.flowerDown()),
                follow(follower, AutoPositions.shootOnOppositeSide),
                instant(() -> robot.ballsShoot()),
                waitMs(1500),
                follow(follower, AutoPositions.OPPFlower),
                waitMs(2500),
                follow(follower, AutoPositions.backupFromOPPFlower),
                instant(() -> robot.ballsStop()),
                follow(follower, AutoPositions.moveToFlowerFromOPP),
                follow(follower, AutoPositions.flower),
                instant(() -> robot.ballsIntake()),
                waitMs(2500),
                instant(() -> robot.ballsStop()),
                follow(follower, AutoPositions.backupFromFlower),
                instant(() -> robot.flowerUP()),
                follow(follower, AutoPositions.shootFlower),
                instant(() -> robot.ballsShoot()),
                waitMs(1500),
                instant(() -> robot.ballsStop()),
                follow(follower, AutoPositions.park1)
        );
        return(command);
    }

    public static Command underHive2(Follower follower, Robot robot)
    {
        Command command = sequential(
                instant(() -> robot.flowerDown()),
                follow(follower, AutoPositions.shootOnOppositeSide),
                instant(() -> robot.ballsShoot()),
                waitMs(1500),
                //instant(() -> robot.ballsStop()),
                follow(follower, AutoPositions.OPPFlower),
                //instant(() -> robot.ballsShoot()),
                waitMs(1500),
                instant(() -> robot.ballsStop()),
                parallel(sequential(waitMs(100), instant(() -> robot.flowerUP())),
                        follow(follower, AutoPositions.park2))
        );
        return(command);
    }

    public static Command parkS1Shoot(Follower follower, Robot robot)
    {
        Command command = sequential(
                follow(follower, AutoPositions.park1)
        );
        return(command);
    }

    public static Command parkS1Flower(Follower follower, Robot robot)
    {
        Command command = sequential(
                follow(follower, AutoPositions.park1)
        );
        return(command);
    }

    public static Command parkS2Flower(Follower follower, Robot robot)
    {
        Command command = sequential(
                follow(follower, AutoPositions.park2)
        );
        return(command);
    }

    public static Command parkCorner(Follower follower, Robot robot)
    {
        Command command = sequential(
                follow(follower, AutoPositions.parkCorner)
        );
        return(command);
    }
}
