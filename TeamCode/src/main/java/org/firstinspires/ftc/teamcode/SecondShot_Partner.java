package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutoCommands;
import org.firstinspires.ftc.teamcode.auto.AutoPositions;
import org.firstinspires.ftc.teamcode.helpers.Storage;
import org.firstinspires.ftc.teamcode.robot.AutoAim;

@Autonomous
public class SecondShot_Partner extends BasicAuto
{
    Command currentCommand = null;
    enum AutoStates
    {INIT,WAIT_FOR_PARTNER, SHOOT, PARK};
    AutoStates currentState = AutoStates.INIT;
    @Override
    public void checkAutoState()
    {
        telemetry.addData("Auto State: ", currentState);
        switch (currentState)
        {
            case INIT:
                follower.setPose(autoPositions.secondShotStart);
                follower.update();
                currentCommand = AutoCommands.setUpandWaitForPartnerSecondShot(follower, robot, cameraFunctions, Storage.teamColor,20000);
                schedule(currentCommand);
                currentState = AutoStates.WAIT_FOR_PARTNER;
                break;
            case WAIT_FOR_PARTNER:
                if(!Scheduler.isRunning(currentCommand))
                {
                    Command upCommand = AutoCommands.shoot_SecondSide(follower, robot);
                    Command downCommand = AutoCommands.parkS2Flower(follower, robot);
                    CameraFunctions.HivePosition actualHiveosition = cameraFunctions.checkHivePosition(Storage.teamColor);
                    AutoCommands.HiveUpDown upDown = AutoCommands.nextCommand(AutoCommands.HiveSide.SECONDTILT, actualHiveosition,
                            upCommand,
                            downCommand);
                    if(upDown == AutoCommands.HiveUpDown.UP)
                    {
                        currentState = AutoStates.SHOOT;
                        currentCommand = upCommand;
                    }
                    else
                    {
                        currentState = AutoStates.PARK;
                        currentCommand = downCommand;
                    }
                }
                break;
            case SHOOT:
            case PARK:
                // there is no further action
                break;
        }
    }
}