package org.firstinspires.ftc.teamcode.helpers;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Robot;

public class Storage
{
    public static OpMode opMode = null;

    public static Robot.TeamColor teamColor = Robot.TeamColor.BLUE;

    public static Pose storedPose = new Pose(0,0,0);

    public enum RobotType {THB, BIOBUZZ};
    //public static RobotType robotType = RobotType.THB;
    public static RobotType robotType = RobotType.BIOBUZZ;
}
