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


    enum AutoStates
    {WAIT_FOR_PARTNER, SHOOT, PARK};
    AutoStates currentState = AutoStates.WAIT_FOR_PARTNER;
    public void checkAutoState()
    {
        switch (currentState)
        {
            case WAIT_FOR_PARTNER:
                if(!follower.isBusy())
                {
                    CameraFunctions.HivePosition position = cameraFunctions.checkHivePosition(robot.teamColor);
                    AutoCommands.HiveUpDown upDown = AutoCommands.nextCommand(Storage.teamColor, position,
                            AutoCommands.shoot_SecondSide(follower, robot),
                            AutoCommands.parkS2Flower(follower, robot));
                    if(upDown == AutoCommands.HiveUpDown.UP)
                        currentState = AutoStates.SHOOT;
                    else
                        currentState = AutoStates.PARK;
                }
                break;
            case SHOOT:
            case PARK:
                // there is no further action
                break;
        }
    }

    @Override
    public void start()
    {
        cameraFunctions.resumeStreaming();

        follower.setPose(autoPositions.secondShotStart);
        follower.update();
        schedule(AutoCommands.waitForPartnerSecondShot(cameraFunctions, Storage.teamColor, 25000));

        robot.setLauncherTargetRPM(AutoCommands.launcherAutoSpeed);

    }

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
        checkAutoState();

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