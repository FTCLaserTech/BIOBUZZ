package org.firstinspires.ftc.teamcode.robot.vision;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import org.opencv.core.Point;
//import robot.Robot;
//import robot.TelemetryConstants;
//import org.firstinspires.ftc.teamcode.helpers.TaskTimer;

public class ArtifactDetection
{
    public enum Artifact {YELLOW, RED, BLUE, NONE};
    public final Artifact color;
    public final String className;
    public final int classId;
    public final double confidence;
    public final double targetArea;
    public final Point rawPosition;
    public final Point rawAngle;
    public Pose projection;
//    private final ArtifactProjection projection;

    public ArtifactDetection(LLResultTypes.DetectorResult detection, LLResultTypes.CalibrationResult calibration) {
        className = detection.getClassName();
        if (className.equals("yellow") || className.equals("Yellow")) {
            color = Artifact.YELLOW;
        } else if (className.equals("red") || className.equals("Red")) {
            color = Artifact.RED;
        } else if (className.equals("blue") || className.equals("Blue")) {
            color = Artifact.BLUE;
        } else {
            color = Artifact.NONE;
        }
        classId = detection.getClassId();
        confidence = detection.getConfidence();
        targetArea = detection.getTargetArea();
        rawPosition = new Point(detection.getTargetXPixels(), detection.getTargetYPixels());
        rawAngle = new Point(detection.getTargetXDegrees(), detection.getTargetYDegrees());

        //TaskTimer.start("Project");
        projection = calculateProjectedPosition();
        //TaskTimer.end("Project");
//        projection = new Pose();
    }

    public Pose calculateProjectedPosition() {
        // Convert Limelight angles (degrees → radians)
        double yaw = Math.toRadians(rawAngle.x);   // tx (left/right)
        double pitch = Math.toRadians(rawAngle.y); // ty (up/down)

        // Add camera mounting pitch (VERY IMPORTANT)
        double totalPitch = Math.toRadians(VisionConstants.LimelightPitchDeg) + pitch;

        // Build ray in robot coordinate frame
        // X = forward, Y = left, Z = up
        double rX = Math.cos(totalPitch) * Math.cos(yaw);
        double rY = Math.cos(totalPitch) * Math.sin(yaw);
        double rZ = Math.sin(totalPitch);

        // Camera position on robot
        double camX = VisionConstants.LimelightForwardOffsetIn;
        double camY = VisionConstants.LimelightLeftOffsetIn;
        double camZ = VisionConstants.LimelightHeightIn;

        // Avoid bad rays (parallel to ground)
        if (Math.abs(rZ) < 1e-6) {
            return new Pose(camX, camY, 0);
        }

        // Solve intersection with ground (z = 0)
        double t = -camZ / rZ;

        // If behind camera → ignore
        if (t < 0) {
            return new Pose(camX, camY, 0);
        }

        t *= VisionConstants.DistanceMultiplier;

        double kx = VisionConstants.XDistanceCorrectionK;
        double ky = VisionConstants.YDistanceCorrectionK;
        double scaleX = 1.0 + kx * t;
        double scaleY = 1.0 + ky * t;

        // Compute ground position
        double x = camX + t * rX * scaleX;
        double y = camY + t * rY * scaleY;

        x *= VisionConstants.XMultiplier;
        y *= VisionConstants.YMultiplier;

        double heading = Math.atan2(y - camY, x - camX);

        /*
        if (TelemetryConstants.VisionArtifacts) {
            Robot.log.addData("Total Pitch", totalPitch);
            Robot.log.addData("tx", rawAngle.x);
            Robot.log.addData("ty", rawAngle.y);
            Robot.log.addData("rZ", rZ);
            Robot.log.addData("t", t);
            Robot.log.addData("Projected X", x);
            Robot.log.addData("Projected Y", y);
        }
        */

        return new Pose(x, y, heading);
    }
//
//    public Pose oldCalculateProjectedPosition() {
//        double[][] artifactPositionMatrix = new double[][]{{rawPosition.x}, {rawPosition.y}, {1}};
//
//        RealMatrix K = LimelightVision.CameraCalibration;
//        RealMatrix p = MatrixUtils.createRealMatrix(artifactPositionMatrix);
//        RealMatrix invK = MatrixUtils.inverse(K);
//        RealMatrix ray = invK.multiply(p);
//
//        double rx = ray.getEntry(0, 0);
//        double ry = ray.getEntry(1, 0);
//        double rz = ray.getEntry(2, 0);
//
//        double mag = Math.sqrt(rx * rx + ry * ry + rz * rz);
//        rx /= mag;
//        ry /= mag;
//        rz /= mag;
//
//        double pitch = Math.toRadians(VisionConstants.LimelightPitchDeg);
//
//        double rY = ry * Math.cos(pitch) - rz * Math.sin(pitch);
//        double rZ = ry * Math.sin(pitch) + rz * Math.cos(pitch);
//        double rX = rx;
//
//        double camX = VisionConstants.LimelightForwardOffsetIn;
//        double camY = VisionConstants.LimelightLeftOffsetIn;
//        double camZ = VisionConstants.LimelightHeightIn;
//
//        if (Math.abs(rZ) < 1e-6) {
//            return new Pose(camX, camY, 0);
//        }
//
//        double t = -camZ / rZ;
//
//        if (t < 0) {
//            return new Pose(camX, camY, 0);
//        }
//
//        double x = camX + t * rX;
//        double y = camY + t * rY;
//
//        double heading = Math.atan2(y - camY, x - camX);
//
//        Robot.log.addData("Ray Z", rZ);
//        Robot.log.addData("t", t);
//        Robot.log.addData("Projected X", x);
//        Robot.log.addData("Projected Y", y);
//
//        return new Pose(x, y, heading);
//
////        double d = VisionConstants.LimelightHeightIn;
////        Pose projectedArtifactPosition = new Pose(r.getEntry(0, 0) * d, r.getEntry(1, 0) * d);
////        return new Pose(projectedArtifactPosition.x * VisionConstants.XMultiplier, projectedArtifactPosition.y * VisionConstants.YMultiplier, actualSampleLocation.angle);
////        return new Pose();
//

    /// /        final double camX = VisionConstants.LimelightForwardOffsetIn;
    /// /        final double camY = VisionConstants.LimelightLeftOffsetIn;
    /// /        final double camZ = VisionConstants.LimelightHeightIn;
    /// /
    /// /        double yawDeg = rawAngle.x;   // +left
    /// /        double pitchDeg = rawAngle.y; // +up
    /// /
    /// /        try {
    /// /            double[] camMat = calibration.getCamMatVector();
    /// /            double[] dist = calibration.getDistortionCoefficients();
    /// /
    /// /            // Expected flattened camera matrix: [fx,0,cx,0,fy,cy,0,0,1]
    /// /            if (camMat != null && camMat.length >= 6) {
    /// /                double fx = camMat[0];
    /// /                double cx = camMat[2];
    /// /                double fy = camMat[4];
    /// /                double cy = camMat[5];
    /// /
    /// /                if (fx != 0.0 && fy != 0.0) {
    /// /                    double nx = (rawPosition.x - cx) / fx;
    /// /                    double ny = (rawPosition.y - cy) / fy;
    /// /
    /// /                    yawDeg = Math.toDegrees(Math.atan(nx));
    /// /                    pitchDeg = Math.toDegrees(Math.atan(ny));
    /// /                }
    /// /            }
    /// /
    /// /            // Distortion coefficients currently unused; reserved for future undistortion.
    /// /            if (dist != null && dist.length == 0) {
    /// /                // no-op
    /// /            }
    /// /        } catch (Exception ignored) {
    /// /            // Keep detector angles if calibration data is unavailable.
    /// /        }
    /// /
    /// /        // Convert to radians and include fixed mount pitch.
    /// /        double yaw = Math.toRadians(yawDeg);
    /// /        double totalPitch = Math.toRadians(VisionConstants.LimelightPitchDeg + pitchDeg);
    /// /
    /// /        // Camera ray direction in robot frame.
    /// /        // x: forward, y: left, z: up
    /// /        double cosPitch = Math.cos(totalPitch);
    /// /        double dirX = cosPitch * Math.cos(yaw);
    /// /        double dirY = cosPitch * Math.sin(yaw);
    /// /        double dirZ = Math.sin(totalPitch);
    /// /
    /// /        // Intersect ray p(t) = cam + t*dir with floor z=0.
    /// /        if (Math.abs(dirZ) < 1e-6) {
    /// /            return new Pose(camX, camY, 0.0); // near-parallel to floor
    /// /        }
    /// /
    /// /        double t = -camZ / dirZ;
    /// /        if (t <= 0 || Double.isNaN(t) || Double.isInfinite(t)) {
    /// /            return new Pose(camX, camY, 0.0); // behind camera / invalid
    /// /        }
    /// /
    /// /        double x = camX + t * dirX;
    /// /        double y = camY + t * dirY;
    /// /        double heading = Math.atan2(y - camY, x - camX); // bearing from robot frame +X
    /// /
    /// /        return new Pose(x, y, heading);
//    }
    public Pose getFieldPose(Pose robotPose) {
        double cosHeading = Math.cos(robotPose.heading());
        double sinHeading = Math.sin(robotPose.heading());
        double fieldX = robotPose.x() + projection.x() * cosHeading - projection.y() * sinHeading;
        double fieldY = robotPose.y() + projection.x() * sinHeading + projection.y() * cosHeading;
        double fieldHeading = robotPose.heading() + projection.heading();
        return new Pose(fieldX, fieldY, fieldHeading);
    }
}