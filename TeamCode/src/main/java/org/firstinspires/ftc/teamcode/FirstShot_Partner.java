package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutoCommands;
import org.firstinspires.ftc.teamcode.helpers.Storage;

//@Disabled
@Autonomous
public class FirstShot_Partner extends BasicAuto
{
    Command currentCommand = null;
    enum AutoStates {INIT, START, WAIT_FOR_PARTNER, SHOOT2, WAIT_FOR_PARTNER2, SHOOT3, PARK};
    AutoStates currentState = AutoStates.INIT;
    @Override
    public void checkAutoState()
    {
        switch (currentState)
        {
            case INIT:
                follower.setPose(autoPositions.firstShotStart);
                follower.update();
                currentCommand = AutoCommands.firstSequenceScoring(follower, robot);
                schedule(currentCommand);
                currentState = AutoStates.START;
                break;
            case START: // shoot preload and pickup corner
                if(!Scheduler.isRunning(currentCommand))
                {
                    Command upCommand = AutoCommands.shoot2_FirstSide(follower, robot);
                    Command downCommand = AutoCommands.waitForPartnerFirstShot(cameraFunctions, Storage.teamColor, 15000);
                    CameraFunctions.HivePosition position = cameraFunctions.checkHivePosition(Storage.teamColor);
                    AutoCommands.HiveUpDown upDown = AutoCommands.nextCommand(AutoCommands.HiveSide.FIRSTTILT, position,
                            upCommand,
                            downCommand);
                    if (upDown == AutoCommands.HiveUpDown.UP)
                    {
                        currentState = AutoStates.SHOOT2;
                        currentCommand = upCommand;
                    }
                    else
                    {
                        currentState = AutoStates.WAIT_FOR_PARTNER;
                        currentCommand = downCommand;
                    }
                }
                break;
            case WAIT_FOR_PARTNER:
                if(!Scheduler.isRunning(currentCommand))
                {
                    Command upCommand = AutoCommands.shoot2_FirstSide(follower, robot);
                    Command downCommand = AutoCommands.parkS1Shoot(follower, robot);
                    CameraFunctions.HivePosition position = cameraFunctions.checkHivePosition(Storage.teamColor);
                    AutoCommands.HiveUpDown upDown = AutoCommands.nextCommand(AutoCommands.HiveSide.FIRSTTILT, position,
                            upCommand,
                            downCommand);
                    if(upDown == AutoCommands.HiveUpDown.UP)
                    {
                        currentState = AutoStates.SHOOT2;
                        currentCommand = upCommand;
                    }
                    else
                    {
                        currentState = AutoStates.PARK;
                        currentCommand = downCommand;
                    }
                }
                break;
            case SHOOT2: // shoot corner and pickup flower
                if(!Scheduler.isRunning(currentCommand))
                {
                    Command upCommand = AutoCommands.shoot3_FirstSide(follower, robot);
                    Command downCommand = AutoCommands.parkS1Shoot(follower, robot);
                    CameraFunctions.HivePosition position = cameraFunctions.checkHivePosition(Storage.teamColor);
                    AutoCommands.HiveUpDown upDown = AutoCommands.nextCommand(AutoCommands.HiveSide.FIRSTTILT, position,
                            upCommand,
                            downCommand);
                    if(upDown == AutoCommands.HiveUpDown.UP)
                    {
                        currentState = AutoStates.SHOOT3;
                        currentCommand = upCommand;
                    }
                    else
                    {
                        currentState = AutoStates.PARK;
                        currentCommand = downCommand;
                    }
                }
                break;
            case WAIT_FOR_PARTNER2:
                if(!Scheduler.isRunning(currentCommand))
                {
                    Command upCommand = AutoCommands.shoot3_FirstSide(follower, robot);
                    Command downCommand = AutoCommands.parkS1Shoot(follower, robot);
                    CameraFunctions.HivePosition position = cameraFunctions.checkHivePosition(Storage.teamColor);
                    AutoCommands.HiveUpDown upDown = AutoCommands.nextCommand(AutoCommands.HiveSide.FIRSTTILT, position,
                            upCommand,
                            downCommand);
                    if(upDown == AutoCommands.HiveUpDown.UP)
                    {
                        currentState = AutoStates.SHOOT3;
                        currentCommand = upCommand;
                    }
                    else
                    {
                        currentState = AutoStates.PARK;
                        currentCommand = downCommand;
                    }
                }
                break;
            case SHOOT3:
            case PARK:
                // nothing more to do
                break;
        }
    }
}