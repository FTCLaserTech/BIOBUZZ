package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;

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

@Autonomous
public class FirstShot_Solo extends BasicAuto
{
    Command currentCommand = null;
    enum AutoStates
    {INIT, START, UNDER_HIVE, STAY_SHOOT, STAY_SHOOT2, UNDER_HIVE2};
    AutoStates currentState = AutoStates.START;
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
            case START:
                if(!Scheduler.isRunning(currentCommand))
                {
                    Command upCommand = AutoCommands.shoot2_FirstSide(follower, robot);
                    Command downCommand = AutoCommands.underHive(follower, robot);
                    CameraFunctions.HivePosition position = cameraFunctions.checkHivePosition(Storage.teamColor);
                    AutoCommands.HiveUpDown upDown = AutoCommands.nextCommand(AutoCommands.HiveSide.FIRSTTILT, position,
                            upCommand,
                            downCommand);
                    if(upDown == AutoCommands.HiveUpDown.UP)
                    {
                        currentState = AutoStates.STAY_SHOOT;
                        currentCommand = upCommand;
                    }
                    else
                    {
                        currentState = AutoStates.UNDER_HIVE;
                        currentCommand = downCommand;
                    }
                }
                break;
            case UNDER_HIVE:
                // there is no further action
                break;
            case STAY_SHOOT:
                if(!Scheduler.isRunning(currentCommand))
                {
                    Command upCommand = AutoCommands.shoot3_FirstSide(follower, robot);
                    Command downCommand = AutoCommands.underHive2(follower, robot);
                    CameraFunctions.HivePosition position = cameraFunctions.checkHivePosition(Storage.teamColor);
                    AutoCommands.HiveUpDown upDown = AutoCommands.nextCommand(AutoCommands.HiveSide.FIRSTTILT, position,
                            upCommand,
                            downCommand);
                    if(upDown == AutoCommands.HiveUpDown.UP)
                    {
                        currentState = AutoStates.STAY_SHOOT2;
                        currentCommand = upCommand;
                    }
                    else
                    {
                        currentState = AutoStates.UNDER_HIVE2;
                        currentCommand = downCommand;
                    }
                }
                break;
            case STAY_SHOOT2:
                break;
            case UNDER_HIVE2:
                break;
        }
    }

}