package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.match;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.auto.AutoPositions;
import org.firstinspires.ftc.teamcode.helpers.Storage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.AutoAim;

import java.util.EnumMap;
import java.util.Map;

@Autonomous
public class FirstShot_Solo extends OpMode
{
    private Follower follower;
    private Robot robot;
    private CameraFunctions cameraFunctions;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private AutoPositions autoPositions;
    private AutoAim autoAim;

    @Override
    public void init()
    {
        Storage.opMode = this;
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        robot = new Robot(hardwareMap);
        cameraFunctions = new CameraFunctions(hardwareMap);
        cameraFunctions.stopStreaming();
        autoPositions = new AutoPositions(poseFactory);
        autoAim = new AutoAim();

    }

    @Override
    public void init_loop()
    {
        // select the color
        telemetry.addLine("X to switch color");
        telemetry.addData("Color: ", robot.teamColor);
        if(gamepad1.xWasPressed())
        {
            if(robot.teamColor == Robot.TeamColor.BLUE)
                robot.teamColor = Robot.TeamColor.RED;
            else
                robot.teamColor = Robot.TeamColor.BLUE;
        }

        // turn on/off streaming and check the hive position if on
        if(cameraFunctions.isStreamingOn())
        {
            telemetry.addLine("Y to turn OFF streaming");
            telemetry.addData("Hive Position: ", cameraFunctions.checkHivePosition(robot.teamColor));
            if(gamepad1.yWasPressed())
            {
                cameraFunctions.stopStreaming();
            }
        }
        else
        {
            telemetry.addLine("Y to turn ON streaming");
            if(gamepad1.yWasPressed())
            {
                cameraFunctions.resumeStreaming();
            }
        }

        if (gamepad1.right_trigger > 0)
        {
            robot.ballsShoot();
        }
        else if (gamepad1.left_trigger > 0)
        {
            robot.ballsIntake();
        }
        else if (gamepad1.left_bumper)
        {
            robot.ballsOuttake();
        }
        else
        {
            robot.ballsStop();
        }

        telemetry.update();
    }


    /*
    EnumMap<CameraFunctions.HivePosition, Command> hiveCases = new EnumMap<>(CameraFunctions.HivePosition.class);
    hiveCases.put(CameraFunctions.HivePosition.SCORING, stayshoot);
    hiveCases.put(CameraFunctions.HivePosition.NA, underHive);
    hiveCases.put(CameraFunctions.HivePosition.AUDIENCE, underHive);

     */

    @Override
    public void start()

    {
        cameraFunctions.resumeStreaming();

        Command scoringShoot2 = sequential(
                follow(follower, autoPositions.shootFlower),
                instant(() -> robot.ballsShoot()),
                //extras.IntakeForward,
                waitMs(1500),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.park1)
                );

        Command scoringShootOpposite = sequential(
                instant(() -> robot.flowerDown()),
                follow(follower, autoPositions.shootOnOppositeSide),
                instant(() -> robot.ballsShoot()),
                waitMs(1500),
                //instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.OPPFlower),
                //instant(() -> robot.ballsShoot()),
                waitMs(1500),
                instant(() -> robot.ballsStop()),
                parallel(sequential(waitMs(100),instant(()-> robot.flowerUP())),
                   follow(follower, autoPositions.park2))
                );

                EnumMap<CameraFunctions.HivePosition, Command> hiveCases2 = null;

        switch (Storage.teamColor)
        {
            case BLUE:
                hiveCases2 = new EnumMap<>(Map.of(
                        CameraFunctions.HivePosition.NA, scoringShootOpposite,
                        CameraFunctions.HivePosition.AUDIENCE, scoringShootOpposite,
                        CameraFunctions.HivePosition.SCORING, scoringShoot2
                ));
                break;
            case RED:
                hiveCases2 = new EnumMap<>(Map.of(
                        CameraFunctions.HivePosition.NA, scoringShoot2,
                        CameraFunctions.HivePosition.AUDIENCE, scoringShoot2,
                        CameraFunctions.HivePosition.SCORING, scoringShootOpposite
                ));
                break;

        }
        Command checkhiveposition2 = match(() -> cameraFunctions.checkHivePosition(robot.teamColor), hiveCases2);

        Command stayshoot = sequential(
                instant(() -> robot.ballsShoot()),
                waitMs(1500),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.moveToFlower),
                instant(() -> robot.flowerDown()),
                follow(follower, autoPositions.flower),
                instant(() -> robot.ballsIntake()),
                waitMs(2500),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.backupFromFlower),
                instant(() -> robot.flowerUP()),
                checkhiveposition2
                );

        Command underHive = sequential(
                follow(follower, autoPositions.reverseForUnderHive),
                instant(() -> robot.flowerDown()),
                follow(follower, autoPositions.shootOnOppositeSide),
                instant(() -> robot.ballsShoot()),
                waitMs(1500),
                follow(follower, autoPositions.OPPFlower),
                waitMs(2500),
                follow(follower, autoPositions.backupFromOPPFlower),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.moveToFlowerFromOPP),
                follow(follower, autoPositions.flower),
                instant(() -> robot.ballsIntake()),
                waitMs(2500),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.backupFromFlower),
                instant(() -> robot.flowerUP()),
                follow(follower, autoPositions.shootFlower),
                instant(() -> robot.ballsShoot()),
                waitMs(1500),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.park1)
                );

        EnumMap<CameraFunctions.HivePosition, Command> hiveCases1 = null;

        switch (Storage.teamColor)
        {
            case BLUE:
                hiveCases1 = new EnumMap<>(Map.of(
                        CameraFunctions.HivePosition.NA, underHive,
                        CameraFunctions.HivePosition.AUDIENCE, underHive,
                        CameraFunctions.HivePosition.SCORING, stayshoot
                ));
                break;
            case RED:
                hiveCases1 = new EnumMap<>(Map.of(
                        CameraFunctions.HivePosition.NA, stayshoot,
                        CameraFunctions.HivePosition.AUDIENCE, stayshoot,
                        CameraFunctions.HivePosition.SCORING, underHive
                ));
                break;
        }
        Command checkhiveposition1 = match(() -> cameraFunctions.checkHivePosition(robot.teamColor), hiveCases1);


        Command firstSequence = sequential(
                follow(follower, autoPositions.shootFlower),
                waitMs(2500),
                instant(() -> robot.ballsShoot()),
                waitMs(1000),
                instant(() -> robot.ballsIntake()),
                follow(follower, autoPositions.moveToCornerFromScoringLaunch),
                waitMs(1000),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.moveFromCornerToScoring),
                checkhiveposition1
        );


        follower.setPose(autoPositions.path1Start);
        follower.update();
        //firstSequence.schedule();
        schedule(firstSequence);

        robot.setLauncherTargetRPM(2180);


    }
    //CameraFunctions.HivePosition hivePosition = CameraFunctions.HivePosition.NA;

    @Override
    public void loop()
    {
        CameraFunctions.HivePosition hivePosition = cameraFunctions.checkHivePosition(robot.teamColor);
        telemetry.addData("Hive Position: ", hivePosition);

        // recalc and update the launcher speed each time through the loop
        robot.updateLauncher();
        telemetry.addData("Launcher Target Speed: ", robot.getLauncherTargetRPM());
        telemetry.addData("Launcher Actual Speed: ", robot.getLauncherActualRPM());

        follower.update();
        Scheduler.execute();

        double turretAngle = Math.toDegrees(autoAim.calcTurretPosition(follower, robot.getBallVelocity()));
        robot.setTurretTargetPositionDegrees(turretAngle);
        robot.updateTurret();
        //cameraFunctions.checkHivePosition(robot.teamColor);
        // add your other methods needed in the loop here

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());

        telemetry.update();
    }

    @Override
    public void stop()
    {
        Storage.storedPose = follower.pose();
        cameraFunctions.closeCamera();
    }
}