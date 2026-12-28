package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutoCommands;

@Autonomous
public class ParkCorner extends BasicAuto
{
    enum AutoStates {INIT,PARK};
    AutoStates currentState = AutoStates.INIT;
    @Override
    public void checkAutoState()
    {
        switch (currentState)
        {
            case INIT:
                follower.setPose(autoPositions.cornerParkStart);
                follower.update();
                schedule(AutoCommands.parkCorner(follower, robot));
                currentState = AutoStates.PARK;
                break;
            case PARK:
                // nothing more to do
                break;
        }
    }
}