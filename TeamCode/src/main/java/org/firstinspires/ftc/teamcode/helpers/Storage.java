package org.firstinspires.ftc.teamcode.helpers;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Robot;

public class Storage
{
    public static OpMode opMode = null;

    public static Robot.TeamColor teamColor = Robot.TeamColor.BLUE;

    public enum RobotType {THB, BIOBUZZ};
    public static RobotType robotType = RobotType.THB;
    //private static RobotType robotType = RobotType.BIOBUZZ;
}
