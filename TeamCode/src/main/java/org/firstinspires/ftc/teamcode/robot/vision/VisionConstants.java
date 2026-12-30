package org.firstinspires.ftc.teamcode.robot.vision;

//import auto.config.AutoPose;

import com.bylazar.configurables.annotations.Configurable;
import org.opencv.core.Point;

@Configurable
public class VisionConstants {
    public static boolean PanelsEnabled = false;
    public static boolean VisionEnabled = true;
    public static boolean TeleopVisionEnabled = false;
    public static boolean LimelightStartOnInit = false;

    public static double ShowPipelineSwitchSeconds = 2;
    public static double ShowAlignSeconds = 1;

    public static double AprilTagServoAngle = 0.3;
    public static double ArtifactDetectionServoAngle = 0.42;

    public static double limelightCalOffset = 70.75;

    public static int RedGoalTagID = 24;
    public static int BlueGoalTagID = 20;

    public static boolean UseMegaTag2 = false;
    public static boolean HeadingDegrees = true;
    public static double HeadingOffset = -90;
    public static boolean SetAprilTagPose = true;

    public static double ArtifactMarkerDiameter = 3.0;

    public static Point Resolution = new Point(940, 480);

    public static double TagPoseXMultiplier = 1.0;
    public static double TagPoseYMultiplier = 1.0;


    public static int LimelightPollRateHz = 100;
    public static int LimelightAprilTagPipelineIndex = 1;
    public static int LimelightBallDetectionPipelineIndex = 0;
    // Robot-centered Limelight mount offsets.
    public static double LimelightForwardOffsetIn = 8.5;
    public static double LimelightLeftOffsetIn = 0.0;
    public static double LimelightHeightIn = 9.75;
    public static double LimelightPitchDeg = -26.0;

    public static double DistanceMultiplier = 1.0;

    public static double XMultiplier = 0.7;
    public static double XDistanceCorrectionK = 0.0085;

    public static double YMultiplier = -1.0;
    public static double YDistanceCorrectionK = 0.002;

//    public static AutoPose aprilTagPose = new AutoPose(127.6, 130.3, Math.toRadians(216));
}
