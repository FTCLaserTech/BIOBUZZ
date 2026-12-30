package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.AutoCommands;
import org.firstinspires.ftc.teamcode.robot.vision.ArtifactDetection;
import org.firstinspires.ftc.teamcode.robot.vision.ArtifactIntakePathGenerator;

@Autonomous
public class BallFinder extends BasicAuto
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
                Path autoPath = ArtifactIntakePathGenerator.buildPath(follower, follower.pose(),
                        robot.vision.getDetectionPoses(follower.pose()), 4, true);
                schedule(follow(follower,autoPath));
                currentState = AutoStates.PARK;
                break;
            case PARK:
                // nothing more to do
                break;
        }
    }
}