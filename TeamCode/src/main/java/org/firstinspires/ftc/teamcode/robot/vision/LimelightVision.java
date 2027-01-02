package org.firstinspires.ftc.teamcode.robot.vision;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.apache.commons.math3.linear.MatrixUtils;
import org.apache.commons.math3.linear.RealMatrix;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.opencv.core.Point;
//import robot.Robot;
//import robot.TelemetryConstants;

import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.robot.vision.VisionConstants.limelightCalOffset;

/*
 * Mid: https://gpucloud.limelightvision.com/train/7c4569de/result
 * 2K+ Images: https://gpucloud.limelightvision.com/train/ce900b49/result
 * Better Annotations:
 */
public class LimelightVision {
    public enum Pipeline {
        APRIL_TAG,
        ARTIFACT_DETECTION
    }

    public static RealMatrix CameraCalibration = null;

    private final Limelight3A limelight;
    private boolean enabled = false;
    public boolean exists = false;

    public final ArrayList<ArtifactDetection> detections = new ArrayList<>();
    public final ArtifactMapping mapping = new ArtifactMapping();
    public final ArtifactIntakePathGenerator intakePathPlanner = new ArtifactIntakePathGenerator();

    private Pipeline currentPipeline = Pipeline.ARTIFACT_DETECTION;

    private Pose lastRobotPose = null;

    private boolean servoOff = false;

    public LimelightVision(HardwareMap hardwareMap)
    {
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if(limelight == null)
        {
            return;
        }
        else
        {
            exists = true;
            limelight.setPollRateHz(VisionConstants.LimelightPollRateHz);

            LLResultTypes.CalibrationResult calibration = limelight.getCalDefault();
            double[] cal = calibration.getCamMatVector();

            CameraCalibration = MatrixUtils.createRealMatrix(new double[][]{
                    new double[]{cal[0], 0.0, cal[2]}, // fx, 0, cy
                    new double[]{0.0, cal[4], cal[5]}, // 0, fy, cy
                    {0.0, 0.0, 1.0}
            });

            if (VisionConstants.LimelightStartOnInit)
            {
                startStream();
            }
        }
    }

    public LLResultTypes.CalibrationResult getCalibration()
    {
        return limelight.getCalDefault();
    }

    public void updateReads(Pose currentPose)
    {
        lastRobotPose = currentPose;
        limelight.updateRobotOrientation((VisionConstants.HeadingDegrees ? Math.toDegrees(currentPose.heading()) : currentPose.heading()));
        if (currentPipeline == Pipeline.ARTIFACT_DETECTION)
            getLatestArtifactDetections();
    }

    public void update()
    {
        ;
    }

    public void setEnabled(boolean enabled)
    {
        if (enabled) {
            startStream();
        } else {
            stopStream();
        }
    }

    public boolean isEnabled()
    {
        return enabled;
    }

    public void startStream()
    {
        limelight.setPollRateHz(VisionConstants.LimelightPollRateHz);
        limelight.pipelineSwitch(currentPipeline == Pipeline.APRIL_TAG ? VisionConstants.LimelightAprilTagPipelineIndex : VisionConstants.LimelightBallDetectionPipelineIndex);
        limelight.start();
        enabled = true;
    }

    public void stopStream()
    {
        limelight.stop();
        enabled = false;
    }

    public boolean isRunning()
    {
        return limelight.isRunning();
    }

    public boolean isConnected()
    {
        return limelight.isConnected();
    }

    public boolean switchPipeline(Pipeline pipeline)
    {
        if (pipeline == null)
        {
            return false;
        }

        int pipelineIndex = getPipelineIndex(pipeline);
        boolean switched = limelight.pipelineSwitch(pipelineIndex);
        if (switched)
        {
            currentPipeline = pipeline;
        }
        return switched;
    }

    public void setPipelineIndex(int index)
    {
        if (limelight.pipelineSwitch(index))
        {
            if (index == VisionConstants.LimelightAprilTagPipelineIndex)
            {
                currentPipeline = Pipeline.APRIL_TAG;
            }
            else if (index == VisionConstants.LimelightBallDetectionPipelineIndex)
            {
                currentPipeline = Pipeline.ARTIFACT_DETECTION;
            }

        }
    }

    public Pipeline getCurrentPipeline()
    {
        return currentPipeline;
    }

    public LLResult getLatestResult()
    {
        return limelight.getLatestResult();
    }

    public void getLatestArtifactDetections()
    {
        detections.clear();
        LLResult result = getLatestResult();
        LLResultTypes.CalibrationResult calibration = limelight.getCalDefault();

        List<LLResultTypes.DetectorResult> detectorResults = result.getDetectorResults();
        for (LLResultTypes.DetectorResult detectorResult : detectorResults)
        {
            ArtifactDetection detection = new ArtifactDetection(detectorResult, calibration);
            detections.add(detection);
            /*
            if (TelemetryConstants.VisionArtifacts) {
                Robot.log.addLine("Detected Artifact" + String.format("Color:%s Confidence:%.2f Area:%31f Corners:%s XP:%s YP:%s XD:%s YD:%s",
                        detection.color, detection.confidence, detection.targetArea, detectorResult.getTargetCorners(), detectorResult.getTargetXPixels(), detectorResult.getTargetYPixels(), detectorResult.getTargetXDegrees(), detectorResult.getTargetYDegrees()));
            }
            */
        }
        // Update mapping in FIELD coordinates.
        mapping.addDetections(lastRobotPose, detections);
        /*
        if (TelemetryConstants.VisionArtifacts)
            Robot.log.addData("Auto Intake Path", getIdealIntakePath());
        */
    }

    public List<Pose> getDetectionPoses(Pose currentPose)
    {
        List<Pose> poses = new ArrayList<>();
        for (ArtifactDetection detection : detections)
        {
            poses.add(detection.getFieldPose(currentPose));
        }
        return poses;
    }

    public int getIdealIntakePath()
    {
        //divide the camera feed into 3 sections and return the y value of the center of the section the artifact is in, to help with intake pathing, assume getLatestArtifactDetections has already been called and detections is up to date
        if (detections.isEmpty())
        {
            return 0;
        }
        // count how many detections are in each section of 3
        int leftCount = 0;
        int centerCount = 0;
        int rightCount = 0;
        Point resolution = VisionConstants.Resolution;
        for (ArtifactDetection detection : detections)
        {
            if (detection.rawPosition.x < resolution.x / 3)
            {
                leftCount++;
            }
            else if (detection.rawPosition.x < resolution.x * 2 / 3)
            {
                centerCount++;
            }
            else
            {
                rightCount++;
            }
        }
        if (leftCount > centerCount && leftCount > rightCount)
        {
            return 2;
        }
        else if (rightCount > centerCount && rightCount > leftCount)
        {
            return 0;
        }
        else
        {
            return 1;
        }
    }

    public Pose getEstimatedPose()
    {
        Pose3D calculatedPose = VisionConstants.UseMegaTag2 ? limelight.getLatestResult().getBotpose_MT2() : limelight.getLatestResult().getBotpose();
        //Robot.log.addLine(String.format("TagPose, X:%s, Y:%s, R:%s", limelightCalOffset + calculatedPose.getPosition().toUnit(DistanceUnit.INCH).y, 70.75 + calculatedPose.getPosition().toUnit(DistanceUnit.INCH).x, calculatedPose.getOrientation().getYaw(AngleUnit.DEGREES) + VisionConstants.HeadingOffset));
        return new Pose(limelightCalOffset + calculatedPose.getPosition().toUnit(DistanceUnit.INCH).y * VisionConstants.TagPoseXMultiplier, 70.75 - calculatedPose.getPosition().toUnit(DistanceUnit.INCH).x * VisionConstants.TagPoseYMultiplier, calculatedPose.getOrientation().getYaw(AngleUnit.RADIANS) + Math.toRadians(VisionConstants.HeadingOffset));
    }

    public LLStatus getLatestLimelightStatus()
    {
        return limelight.getStatus();
    }

    private int getPipelineIndex(Pipeline pipeline)
    {
        if (pipeline == Pipeline.APRIL_TAG)
        {
            return VisionConstants.LimelightAprilTagPipelineIndex;
        }
        return VisionConstants.LimelightBallDetectionPipelineIndex;
    }

}
