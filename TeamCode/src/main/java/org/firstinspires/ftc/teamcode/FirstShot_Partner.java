package org.firstinspires.ftc.teamcode;


import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.match;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.auto.AutoPositions;
import org.firstinspires.ftc.teamcode.helpers.Storage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.AutoAim;

import java.util.EnumMap;
import java.util.Map;

//@Disabled
@Autonomous
public class FirstShot_Partner extends OpMode
{
    private Follower follower;
    private Robot robot;
    private CameraFunctions cameraFunctions;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private AutoPositions autoPositions;
    private AutoAim autoAim;

    private String command = "";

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

        telemetry.update();
    }

    @Override
    public void start()
    {
        cameraFunctions.resumeStreaming();

        Command stayshoot = sequential(
            follow(follower, autoPositions.shootFlower),
            instant(() -> robot.ballsShoot()),
            waitMs(1500),
            instant(() -> robot.ballsStop()),
            follow(follower, autoPositions.park1)
        );

        Command park = sequential(
            follow(follower, autoPositions.park1)
        );

        EnumMap<CameraFunctions.HivePosition, Command> hiveCases4 = null;
        switch (Storage.teamColor)
        {
            case BLUE:
                hiveCases4 = new EnumMap<>(Map.of(
                    CameraFunctions.HivePosition.NA, park,
                    CameraFunctions.HivePosition.AUDIENCE, park,
                    CameraFunctions.HivePosition.SCORING, stayshoot
                ));
                break;
            case RED:
                hiveCases4 = new EnumMap<>(Map.of(
                    CameraFunctions.HivePosition.NA, stayshoot,
                    CameraFunctions.HivePosition.AUDIENCE, stayshoot,
                    CameraFunctions.HivePosition.SCORING, park
                ));
                break;
        }
        Command checkhiveposition4 = match(() -> cameraFunctions.checkHivePosition(robot.teamColor), hiveCases4);

        Command scoringShoot3 = sequential(
                instant(() -> robot.ballsShoot()),
                waitMs(1500),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.moveToFlower),
                instant(() -> robot.flowerDown()),
                follow(follower, autoPositions.flower),
                instant(() -> robot.ballsIntake()),
                waitMs(2000),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.backupFromFlower),
                instant(() -> robot.flowerUP()),
                follow(follower, autoPositions.shootFlower),
                checkhiveposition4
        );

        EnumMap<CameraFunctions.HivePosition, Command> hiveCases3 = null;
        switch (Storage.teamColor)
        {
            case BLUE:
                hiveCases3 = new EnumMap<>(Map.of(
                        CameraFunctions.HivePosition.NA, park,
                        CameraFunctions.HivePosition.AUDIENCE, park,
                        CameraFunctions.HivePosition.SCORING, scoringShoot3
                ));
                break;
            case RED:
                hiveCases3 = new EnumMap<>(Map.of(
                        CameraFunctions.HivePosition.NA, scoringShoot3,
                        CameraFunctions.HivePosition.AUDIENCE, scoringShoot3,
                        CameraFunctions.HivePosition.SCORING, park
                ));
                break;
        }
        Command checkhiveposition3 = match(() -> cameraFunctions.checkHivePosition(robot.teamColor), hiveCases3);

        EnumMap<CameraFunctions.HivePosition, Command> hiveCases2 = null;
        switch (Storage.teamColor)
        {
            case BLUE:
                hiveCases2 = new EnumMap<>(Map.of(
                        CameraFunctions.HivePosition.NA, park,
                        CameraFunctions.HivePosition.AUDIENCE, park,
                        CameraFunctions.HivePosition.SCORING, stayshoot
                ));
                break;
            case RED:
                hiveCases2 = new EnumMap<>(Map.of(
                        CameraFunctions.HivePosition.NA, stayshoot,
                        CameraFunctions.HivePosition.AUDIENCE, stayshoot,
                        CameraFunctions.HivePosition.SCORING, park
                ));
                break;
        }
        Command checkhiveposition2 = match(() -> cameraFunctions.checkHivePosition(robot.teamColor), hiveCases2);

        Command scoringShoot2 = sequential(
                instant(() -> robot.ballsShoot()),
                waitMs(1500),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.moveToFlower),
                instant(() -> robot.flowerDown()),
                follow(follower, autoPositions.flower),
                instant(() -> robot.ballsIntake()),
                waitMs(2000),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.backupFromFlower),
                instant(() -> robot.flowerUP()),
                follow(follower, autoPositions.shootFlower),
                checkhiveposition2
        );

        Command waitForOpponent = sequential(
                waitMs(10000),
                checkhiveposition3
                );

        EnumMap<CameraFunctions.HivePosition, Command> hiveCases1 = null;

        switch (Storage.teamColor)
        {
            case BLUE:
                hiveCases1 = new EnumMap<>(Map.of(
                        CameraFunctions.HivePosition.NA, waitForOpponent,
                        CameraFunctions.HivePosition.AUDIENCE, waitForOpponent,
                        CameraFunctions.HivePosition.SCORING, scoringShoot2
                ));
                break;
            case RED:
                hiveCases1 = new EnumMap<>(Map.of(
                        CameraFunctions.HivePosition.NA, scoringShoot2,
                        CameraFunctions.HivePosition.AUDIENCE, scoringShoot2,
                        CameraFunctions.HivePosition.SCORING, waitForOpponent
                ));
                break;
        }
        Command checkhiveposition1 = match(() -> cameraFunctions.checkHivePosition(robot.teamColor), hiveCases1);


        Command firstSequence = sequential(
                follow(follower, autoPositions.shootFlower),
                waitMs(1500),
                instant(() -> robot.ballsIntake()),
                waitMs(500),
                instant(() -> robot.ballsShoot()),
                waitMs(1500),
                instant(() -> robot.ballsIntake()),
                follow(follower, autoPositions.moveToCornerFromScoringLaunch),
                waitMs(2000),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.moveFromCornerToScoring),
                checkhiveposition1
        );


        follower.setPose(autoPositions.path1Start);
        follower.update();
        //firstSequence.schedule();
        schedule(firstSequence);

        robot.setLauncherTargetRPM(2200);


    }
    //CameraFunctions.HivePosition hivePosition = CameraFunctions.HivePosition.NA;

    @Override
    public void loop()
    {
        telemetry.addLine(command);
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