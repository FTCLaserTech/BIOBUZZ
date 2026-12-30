package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.PathSegment;
import com.pedropathing.paths.PathTracker;
import com.pedropathing.paths.curves.Line;

import org.firstinspires.ftc.teamcode.helpers.PoseHistory;

public class DrawingUtil {
    public static final double ROBOT_RADIUS = 9;
    public static final FieldManager panelsField = PanelsField.INSTANCE.getField();

    private static final Style robotLook = new Style(
            "", "#000", 0.75
    );

    private static final Style historyLook = new Style(
            "", "#4CAF50", 0.75
    );

    public static void init() {
        panelsField.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
    }

    /**
     * This draws everything that will be used in the Follower's telemetryDebug() method. This takes
     * a Follower as an input, so an instance of the DashbaordDrawingHandler class is not needed.
     *
     * @param follower Pedro Follower instance.
     */
    public static void drawDebug(Follower follower) {
        if (follower.currentPath() != null) {
            drawPath(follower.currentPath(), robotLook);
            drawRobot(follower.closestPose(), robotLook);
        }
        //drawPoseHistory(follower.getPoseHistory(), historyLook);
        //drawRobot(follower.getPose(), historyLook);
    }

    /**
     * This draws a robot at a specified Pose with a specified
     * look. The heading is represented as a line.
     *
     * @param pose  the Pose to draw the robot at
     * @param style the parameters used to draw the robot with
     */
    public static void drawRobot(Pose pose, Style style) {
        if (pose == null || Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading())) {
            return;
        }

        panelsField.setStyle(style);
        panelsField.moveCursor(pose.x(), pose.y());
        panelsField.circle(ROBOT_RADIUS);

        Vector2D vt = Vector2D.cartesian(
                Math.cos(pose.heading()),
                Math.sin(pose.heading())
        );
        Vector2D v = Vector2D.polar(vt.magnitude() * ROBOT_RADIUS, vt.theta());
        double x1 = pose.x() + v.x() / 2, y1 = pose.y() + v.y() / 2;
        double x2 = pose.x() + v.x(), y2 = pose.y() + v.y();

        panelsField.setStyle(style);
        panelsField.moveCursor(x1, y1);
        panelsField.line(x2, y2);
    }

    /**
     * This draws a robot at a specified Pose. The heading is represented as a line.
     *
     * @param pose the Pose to draw the robot at
     */
    public static void drawRobot(Pose pose) {
        drawRobot(pose, robotLook);
    }

    /**
     * This draws a Path with a specified look.
     *
     * @param path  the Path to draw
     * @param style the parameters used to draw the Path with
     */
    public static void drawPath(Path path, Style style)
    {
        PathTracker tracker = new PathTracker(path);

        while (!tracker.done())
        {
            PathSegment step = tracker.current();
            int index = tracker.currentIndex();

            if(step.curve instanceof Line)
            {
                Pose start = step.get(0.0);
                Pose end = step.get(1.0);
                // just draw a line between the start and end
                panelsField.setStyle(style);
                panelsField.moveCursor(start.x(), start.y());
                panelsField.line(end.x(), end.y());
            }
            else
            {
                double t = 0.0;
                Pose lastPose = step.get(t);
                while(t < 1.0)
                {
                    t += 0.02;
                    Pose curPose = step.get(t);
                    // interpolate points along the curve and draw them all
                    panelsField.setStyle(style);
                    panelsField.moveCursor(lastPose.x(), lastPose.y());
                    panelsField.line(curPose.x(), curPose.y());
                    lastPose = curPose;
                }
            }

            tracker.advance(); // Move to the next segment
        }
    }

    /**
     * This draws the pose history of the robot.
     *
     * @param poseTracker the PoseHistory to get the pose history from
     * @param style       the parameters used to draw the pose history with
     */
    public static void drawPoseHistory(PoseHistory poseTracker, Style style) {
        panelsField.setStyle(style);

        int size = poseTracker.getXPositionsArray().length;
        for (int i = 0; i < size - 1; i++) {

            panelsField.moveCursor(poseTracker.getXPositionsArray()[i], poseTracker.getYPositionsArray()[i]);
            panelsField.line(poseTracker.getXPositionsArray()[i + 1], poseTracker.getYPositionsArray()[i + 1]);
        }
    }

    /**
     * This draws the pose history of the robot.
     *
     * @param poseTracker the PoseHistory to get the pose history from
     */
    public static void drawPoseHistory(PoseHistory poseTracker) {
        drawPoseHistory(poseTracker, historyLook);
    }

    /**
     * Draws a circle at the specified center with the given radius and style.
     */
    public static void drawCircle(double x, double y, double radius, Style style) {
        panelsField.setStyle(style);
        panelsField.moveCursor(x, y);
        panelsField.circle(radius);
    }

    /**
     * Draws an axis-aligned or rotated rectangle centered at (x,y) with given width, height and heading (degrees).
     * Heading is the forward direction (height) in degrees.
     */
    public static void drawRect(double x, double y, double width, double height, double headingDeg, Style style) {
        panelsField.setStyle(style);

        double rad = Math.toRadians(headingDeg);
        double ux = Math.cos(rad); // forward unit x
        double uy = Math.sin(rad); // forward unit y
        // left perpendicular
        double lx = -uy;
        double ly = ux;

        double halfW = width / 2.0;
        double halfH = height / 2.0;

        // compute corners (clockwise)
        double x1 = x + ux * halfH + lx * halfW;
        double y1 = y + uy * halfH + ly * halfW;

        double x2 = x + ux * halfH - lx * halfW;
        double y2 = y + uy * halfH - ly * halfW;

        double x3 = x - ux * halfH - lx * halfW;
        double y3 = y - uy * halfH - ly * halfW;

        double x4 = x - ux * halfH + lx * halfW;
        double y4 = y - uy * halfH + ly * halfW;

        panelsField.moveCursor(x1, y1);
        panelsField.line(x2, y2);
        panelsField.line(x3, y3);
        panelsField.line(x4, y4);
        panelsField.line(x1, y1);
    }

    /**
     * Draws a simple line between two points with the given style.
     */
    public static void drawLine(double x1, double y1, double x2, double y2, Style style) {
        panelsField.setStyle(style);
        panelsField.moveCursor(x1, y1);
        panelsField.line(x2, y2);
    }

    /**
     * Draws a vector starting at (originX, originY). The given Vector should be a unit or scaled vector;
     * use the scale parameter to control its displayed length.
     */
    public static void drawVector(Vector2D v, double originX, double originY, double scale, Style style) {
        panelsField.setStyle(style);
        double endX = originX + v.x() * scale;
        double endY = originY + v.y() * scale;
        panelsField.moveCursor(originX, originY);
        panelsField.line(endX, endY);
    }

    /**
     * This tries to send the current packet to FTControl Panels.
     */
    public static void sendPacket() {
        panelsField.update();
    }
}
