package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutoCommands;
import org.firstinspires.ftc.teamcode.helpers.Storage;

//@Disabled
@Autonomous
public class FirstShot_Partner extends BasicAuto
{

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
                schedule(AutoCommands.firstSequenceScoring(follower, robot));
                currentState = AutoStates.START;
                break;
            case START: // shoot preload and pickup corner
                if(!follower.isBusy())
                {
                    CameraFunctions.HivePosition position = cameraFunctions.checkHivePosition(Storage.teamColor);
                    AutoCommands.HiveUpDown upDown = AutoCommands.nextCommand(AutoCommands.HiveSide.FIRSTTILT, position,
                            AutoCommands.shoot2_FirstSide(follower, robot),
                            AutoCommands.waitForPartnerFirstShot(cameraFunctions, Storage.teamColor, 15000));
                    if(upDown == AutoCommands.HiveUpDown.UP)
                        currentState = AutoStates.SHOOT2;
                    else
                        currentState = AutoStates.WAIT_FOR_PARTNER;
                }
                break;
            case WAIT_FOR_PARTNER:
                if(!follower.isBusy())
                {
                    CameraFunctions.HivePosition position = cameraFunctions.checkHivePosition(Storage.teamColor);
                    AutoCommands.HiveUpDown upDown = AutoCommands.nextCommand(AutoCommands.HiveSide.FIRSTTILT, position,
                            AutoCommands.shoot2_FirstSide(follower, robot),
                            AutoCommands.parkS1Shoot(follower, robot));
                    if(upDown == AutoCommands.HiveUpDown.UP)
                        currentState = AutoStates.SHOOT2;
                    else
                        currentState = AutoStates.PARK;
                }
                break;
            case SHOOT2: // shoot corner and pickup flower
                if(!follower.isBusy())
                {
                    CameraFunctions.HivePosition position = cameraFunctions.checkHivePosition(Storage.teamColor);
                    AutoCommands.HiveUpDown upDown = AutoCommands.nextCommand(AutoCommands.HiveSide.FIRSTTILT, position,
                            AutoCommands.shoot3_FirstSide(follower, robot),
                            AutoCommands.parkS1Shoot(follower, robot));
                    if(upDown == AutoCommands.HiveUpDown.UP)
                        currentState = AutoStates.SHOOT3;
                    else
                        currentState = AutoStates.PARK;
                }
                break;
            case WAIT_FOR_PARTNER2:
                if(!follower.isBusy())
                {
                    CameraFunctions.HivePosition position = cameraFunctions.checkHivePosition(Storage.teamColor);
                    AutoCommands.HiveUpDown upDown = AutoCommands.nextCommand(AutoCommands.HiveSide.FIRSTTILT, position,
                            AutoCommands.shoot3_FirstSide(follower, robot),
                            AutoCommands.parkS1Shoot(follower, robot));
                    if(upDown == AutoCommands.HiveUpDown.UP)
                        currentState = AutoStates.SHOOT3;
                    else
                        currentState = AutoStates.PARK;
                }
                break;
            case SHOOT3:
            case PARK:
                // nothing more to do
                break;
        }
    }
}