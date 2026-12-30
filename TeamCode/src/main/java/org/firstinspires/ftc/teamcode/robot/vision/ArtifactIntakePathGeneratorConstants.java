package org.firstinspires.ftc.teamcode.robot.vision;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class ArtifactIntakePathGeneratorConstants {
    public static boolean AutoConstrainToBox = true;
    public static double AutoMinX = 0.0;
    public static double AutoMaxX = 141.5;
    public static double AutoMinY = 0.0;
    public static double AutoMaxY = 141.5;
    public static double WallMarginIn = 6.0;
    public static double ApproachBackoffIn = 8.0;
    public static double ApproachMinBackoffIn = 4.0;
    public static double RobotLengthIn = 18.0;
    public static double RobotWidthIn = 18.0;
    public static double RobotMaximumRadius = 7.0;
    public static double ArtifactClearanceIn = 10.0;
    public static double CollisionPenalty = 1000.0;
    public static double HeadingStraightnessWeight = 8.0;
    public static double ReversePenalty = 50.0;

    public static boolean LimitApproachHeading = true;
    public static double RedMinApproachHeadingDeg = -60.0;
    public static double RedMaxApproachHeadingDeg = 80.0;

    public static double BlueMinApproachHeadingDeg = 240.0;
    public static double BlueMaxApproachHeadingDeg = 100.0;
}
