package org.firstinspires.ftc.teamcode;


import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.match;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.auto.AutoCommands;
import org.firstinspires.ftc.teamcode.auto.AutoPositions;
import org.firstinspires.ftc.teamcode.helpers.Storage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.AutoAim;

import java.util.EnumMap;
import java.util.Map;

@Autonomous
public class SecondShot_Partner extends OpMode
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
                waitMs(2000),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.park1)
        );

        Command underHive = sequential(
                waitMs(1000),
                follow(follower, autoPositions.reverseForUnderHive),
                waitMs(2000),
                instant(() -> robot.ballsOuttake()),
                follow(follower, autoPositions.shootOnOppositeSide),
                instant(() -> robot.ballsStop()),
                waitMs(2000),
                follow(follower, autoPositions.goToOppositeFlower),
                instant(() -> robot.flowerDown()),
                follow(follower, autoPositions.OPPFlower),
                instant(() -> robot.ballsShoot()),
                waitMs(3000),
                instant(() -> robot.ballsStop()),
                instant(() -> robot.flowerUP()),
                follow(follower, autoPositions.park2)


                );

        EnumMap<CameraFunctions.HivePosition, Command> hiveCases3 = new EnumMap<>(Map.of(
                CameraFunctions.HivePosition.NA, underHive,
                CameraFunctions.HivePosition.AUDIENCE, underHive,
                CameraFunctions.HivePosition.SCORING, stayshoot
        ));
        Command checkhiveposition3 = match(() -> cameraFunctions.checkHivePosition(robot.teamColor), hiveCases3);


        Command park = sequential(
                follow(follower, autoPositions.park2)
        );

        Command Corner= sequential(
                follow(follower, autoPositions.goToCorner),
                instant(() -> robot.ballsShoot()),
                waitMs(2000),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.movefromcornertoscoreOPP),
                instant(() -> robot.ballsShoot()),
                waitMs(2000),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.park2)

        );

            EnumMap<CameraFunctions.HivePosition, Command> hiveCases2 = new EnumMap<>(Map.of(
                    CameraFunctions.HivePosition.NA, park,
                    CameraFunctions.HivePosition.AUDIENCE,park,
                    CameraFunctions.HivePosition.SCORING, park
                    ));
        Command checkhiveposition2 = match(() -> cameraFunctions.checkHivePosition(robot.teamColor), hiveCases2);

        Command parkSequence = sequential(
                follow(follower, autoPositions.park2)
                /*
                follow(follower, autoPositions.moveFromOPPFlowerToOPPSide),
                follow(follower, autoPositions.shootFlower),
                instant(() -> robot.ballsShoot()),
                waitMs(2000),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.moveToFlower),
                instant(() -> robot.flowerDown()),
                follow(follower,autoPositions.flower),
                instant(() -> robot.ballsIntake()),
                waitMs(1000),
                instant(() -> robot.ballsStop()),
                follow(follower,autoPositions.backupFromFlower),
                instant(() -> robot.flowerUP()),
                follow(follower, autoPositions.shootOnOppositeSide),
                instant(() -> robot.ballsShoot()),
                waitMs(1000),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.park2)

                 */
                );

        Command startSequence = sequential(
                waitMs(2000),
                instant(() -> robot.ballsShoot()),
                waitMs(2000),
                instant(() -> robot.ballsStop()),
                instant(() -> robot.flowerDown()),
                waitMs(500),
                follow(follower, autoPositions.OPPFlower),
                instant(() -> robot.ballsShoot()),
                waitMs(3000),
                instant(() -> robot.ballsStop()),
                follow(follower, autoPositions.backupFromOPPFlower),
                instant(() -> robot.flowerUP()),
                follow(follower, autoPositions.park2)
                );


        EnumMap<CameraFunctions.HivePosition, Command> hiveCases1 = null;
        switch (Storage.teamColor)
        {
            case BLUE:
                hiveCases1 = new EnumMap<>(Map.of(
                        CameraFunctions.HivePosition.NA, parkSequence,
                        CameraFunctions.HivePosition.AUDIENCE, startSequence,
                        CameraFunctions.HivePosition.SCORING, parkSequence
                ));
                break;
            case RED:
                hiveCases1 = new EnumMap<>(Map.of(
                        CameraFunctions.HivePosition.NA, parkSequence,
                        CameraFunctions.HivePosition.AUDIENCE, parkSequence,
                        CameraFunctions.HivePosition.SCORING, startSequence
                ));
                break;
        }
        Command checkhiveposition1 = match(() -> cameraFunctions.checkHivePosition(robot.teamColor), hiveCases1);

        CameraFunctions.HivePosition initialHivePosition = CameraFunctions.HivePosition.AUDIENCE;
        if(robot.teamColor == Robot.TeamColor.BLUE)
        {
            initialHivePosition = CameraFunctions.HivePosition.AUDIENCE;
        }
        else
        {
            initialHivePosition = CameraFunctions.HivePosition.SCORING;
        }
        Command firstSequence = sequential(
                follow(follower, autoPositions.waitToShoot),
                race(
                        AutoCommands.checkHivePosition(cameraFunctions,robot.teamColor, initialHivePosition),
                        waitMs(22000)),
                checkhiveposition1
        );

        follower.setPose(autoPositions.path1StartOPP);
        follower.update();
        //firstSequence.schedule();
        schedule(firstSequence);

        robot.setLauncherTargetRPM(2160);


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