package org.firstinspires.ftc.teamcode.robot.vision;

import com.bylazar.field.Style;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Robot;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import org.firstinspires.ftc.teamcode.pedro.DrawingUtil;

public class ArtifactIntakePathGenerator
{
    public static List<Pose> chooseTargets(Pose startPose, List<Pose> artifactPoses, int maxTargets, boolean autoMode) {
        if (startPose == null || artifactPoses == null || artifactPoses.isEmpty() || maxTargets <= 0)
            return Collections.emptyList();

        ArrayList<Pose> usable = new ArrayList<>(artifactPoses.size());
        if (autoMode && ArtifactIntakePathGeneratorConstants.AutoConstrainToBox) {
            for (Pose p : artifactPoses) {
                if (p == null) continue;
                if (withinBox(p)) usable.add(p);
            }
        } else {
            for (Pose p : artifactPoses)
                if (p != null) usable.add(p);
        }

        if (usable.isEmpty())
            return Collections.emptyList();

        final int k = Math.min(maxTargets, usable.size());

        final int M = Math.min(Math.max(k, 6), usable.size());

        ArrayList<Pose> sorted = new ArrayList<>(usable);
        sorted.sort((a, b) -> Double.compare(dist(startPose, a), dist(startPose, b)));

        Pose[] pts = new Pose[M];
        for (int i = 0; i < M; i++) pts[i] = sorted.get(i);

        if (k == 1) {
            return Collections.singletonList(pts[0]);
        }

        if (k > 3) {
            ArrayList<Pose> result = new ArrayList<>(k);
            boolean[] used = new boolean[M];
            Pose cur = startPose;
            for (int step = 0; step < k; step++) {
                int best = -1;
                double bestD = Double.POSITIVE_INFINITY;
                for (int i = 0; i < M; i++) {
                    if (used[i]) continue;
                    double d = dist(cur, pts[i]) + headingCost(cur, pts[i]);
                    if (d < bestD) {
                        bestD = d;
                        best = i;
                    }
                }
                if (best < 0) break;
                used[best] = true;
                result.add(pts[best]);
                cur = pts[best];
            }
            return result;
        }


        double bestCost = Double.POSITIVE_INFINITY;
        int[] best = null;

        for (int i = 0; i < M; i++) {
            for (int j = 0; j < M; j++) {
                if (j == i) continue;
                if (k == 2) {
                    double c = dist(startPose, pts[i]) + dist(pts[i], pts[j])
                            + headingCost(startPose, pts[i])
                            + headingCost(pts[i], pts[j])
                            + collisionCost(startPose, pts[i], pts[j]);
                    if (c < bestCost) {
                        bestCost = c;
                        best = new int[]{i, j};
                    }
                } else {
                    for (int m = 0; m < M; m++) {
                        if (m == i || m == j) continue;
                        double c = dist(startPose, pts[i]) + dist(pts[i], pts[j]) + dist(pts[j], pts[m])
                                + headingCost(startPose, pts[i])
                                + headingCost(pts[i], pts[j])
                                + headingCost(pts[j], pts[m])
                                + collisionCost(startPose, pts[i], pts[j])
                                + collisionCost(pts[i], pts[j], pts[m]);
                        if (c < bestCost) {
                            bestCost = c;
                            best = new int[]{i, j, m};
                        }
                    }
                }
            }
        }

        if (best == null) return Collections.emptyList();
        ArrayList<Pose> ordered = new ArrayList<>(best.length);
        for (int idx : best) ordered.add(pts[idx]);
        return ordered;
    }

    public static Path buildPath(Follower follower, Pose startPose, List<Pose> artifactPoses, int maxTargets, boolean autoMode) {
        if (follower == null || startPose == null)
            return null;

        List<Pose> targets = chooseTargets(startPose, artifactPoses, maxTargets, autoMode);
        if (targets.isEmpty()) return null;

        Path path = null;

        Pose from = startPose;
        for (int i = 0; i < targets.size(); i++) {
            Pose artifact = targets.get(i);
            Pose nextArtifact = (i + 1 < targets.size()) ? targets.get(i + 1) : null;

            double approachHeading = desiredHeading(from, artifact, nextArtifact);
            Pose approach = approachPose(artifact, approachHeading);
            if (autoMode && ArtifactIntakePathGeneratorConstants.AutoConstrainToBox) {
                approach = wallFollowApproach(approach);
            }

            if(path == null)
            {
                path = Paths.path(Paths.line(from, approach)
                        .linear(from.heading(), approach.heading()));
            }
            else
            {
                path = Paths.path(path, Paths.line(from, approach)
                        .linear(from.heading(), approach.heading()));
            }

            from = approach;
        }

        return path;
    }

    public void renderPlan(Pose startPose, List<Pose> artifactPoses, int maxTargets, boolean autoMode) {
        if (startPose == null || artifactPoses == null || artifactPoses.isEmpty() || maxTargets <= 0)
            return;

        List<Pose> targets = chooseTargets(startPose, artifactPoses, maxTargets, autoMode);
        if (targets.isEmpty()) return;

        for (int i = 0; i < targets.size(); i++) {
            Pose a = (i == 0) ? startPose : targets.get(i - 1);
            Pose b = targets.get(i);

            DrawingUtil.drawLine(
                    a.x(), a.y(),
                    b.x(), b.y(),
                    new Style("", rgba("#FF9900", 0.85), ArtifactMappingConstants.PlannedPathStrokeWidth)
            );

            DrawingUtil.drawCircle(
                    b.x(), b.y(),
                    ArtifactMappingConstants.PlannedPointDiameterIn,
                    new Style(rgba("#FF9900", 0.25), rgba("#FF9900", 0.95), 2.0)
            );
        }

        DrawingUtil.drawCircle(
                startPose.x(), startPose.y(),
                ArtifactMappingConstants.PlannedPointDiameterIn,
                new Style(rgba("#FF9900", 0.10), rgba("#FF9900", 0.95), 2.0)
        );
    }

    private static double dist(Pose a, Pose b) {
        double dx = a.x() - b.x();
        double dy = a.y() - b.y();
        return Math.hypot(dx, dy);
    }

    private static String rgba(String hex, double opacity) {
        if (hex == null) return "";
        String h = hex.trim();
        if (h.startsWith("#")) h = h.substring(1);
        if (h.length() == 3) {
            h = "" + h.charAt(0) + h.charAt(0) + h.charAt(1) + h.charAt(1) + h.charAt(2) + h.charAt(2);
        }
        if (h.length() != 6) return hex;

        int r = Integer.parseInt(h.substring(0, 2), 16);
        int g = Integer.parseInt(h.substring(2, 4), 16);
        int b = Integer.parseInt(h.substring(4, 6), 16);

        double a = Math.max(0.0, Math.min(1.0, opacity));
        return "rgba(" + r + "," + g + "," + b + "," + a + ")";
    }

    private static boolean withinBox(Pose p) {
        double x = p.x();
        double y = p.y();
        return x >= ArtifactIntakePathGeneratorConstants.AutoMinX
                && x <= ArtifactIntakePathGeneratorConstants.AutoMaxX
                && y >= ArtifactIntakePathGeneratorConstants.AutoMinY
                && y <= ArtifactIntakePathGeneratorConstants.AutoMaxY;
    }

    private static boolean nearWall(Pose p) {
        double m = Math.max(ArtifactIntakePathGeneratorConstants.WallMarginIn, ArtifactIntakePathGeneratorConstants.RobotMaximumRadius);
        return p.x() <= ArtifactIntakePathGeneratorConstants.AutoMinX + m
                || p.x() >= ArtifactIntakePathGeneratorConstants.AutoMaxX - m
                || p.y() <= ArtifactIntakePathGeneratorConstants.AutoMinY + m
                || p.y() >= ArtifactIntakePathGeneratorConstants.AutoMaxY - m;
    }

    private static Pose wallFollowApproach(Pose approach) {
        double inset = Math.max(ArtifactIntakePathGeneratorConstants.WallMarginIn, ArtifactIntakePathGeneratorConstants.RobotMaximumRadius);
        double minX = ArtifactIntakePathGeneratorConstants.AutoMinX + inset;
        double maxX = ArtifactIntakePathGeneratorConstants.AutoMaxX - inset;
        double minY = ArtifactIntakePathGeneratorConstants.AutoMinY + inset;
        double maxY = ArtifactIntakePathGeneratorConstants.AutoMaxY - inset;

        double x = clamp(approach.x(), minX, maxX);
        double y = clamp(approach.y(), minY, maxY);
        return new Pose(x, y, approach.heading());
    }

    private static double wrapRadians(double r) {
        while (r <= -Math.PI) r += 2.0 * Math.PI;
        while (r > Math.PI) r -= 2.0 * Math.PI;
        return r;
    }

    private static double headingCost(Pose from, Pose to) {
        double desired = Math.atan2(to.y() - from.y(), to.x() - from.x());
        double diff = Math.abs(wrapRadians(desired - from.heading()));
        double reverse = diff > (Math.PI / 2.0) ? ArtifactIntakePathGeneratorConstants.ReversePenalty : 0.0;
        return diff * ArtifactIntakePathGeneratorConstants.HeadingStraightnessWeight + reverse;
    }

    private static double desiredHeading(Pose from, Pose to, Pose next) {
        if (next == null) {
            return limitHeading(Math.atan2(to.y() - from.y(), to.x() - from.x()));
        }
        double h1 = Math.atan2(to.y() - from.y(), to.x() - from.x());
        double h2 = Math.atan2(next.y() - to.y(), next.x() - to.x());
        double dx = Math.cos(h1) + Math.cos(h2);
        double dy = Math.sin(h1) + Math.sin(h2);
        if (Math.hypot(dx, dy) < 1e-6)
            return limitHeading(h1);
        return limitHeading(Math.atan2(dy, dx));
    }

    private static double limitHeading(double headingRad) {
        if (!ArtifactIntakePathGeneratorConstants.LimitApproachHeading)
            return headingRad;

        double h = wrapRadians(headingRad);

        double lo = wrapRadians(Math.toRadians(ArtifactIntakePathGeneratorConstants.RedMinApproachHeadingDeg));
        double hi = wrapRadians(Math.toRadians(ArtifactIntakePathGeneratorConstants.RedMaxApproachHeadingDeg));

        double clamped;
        if (lo <= hi) {
            clamped = clamp(h, lo, hi);
        } else {
            double dToLo = Math.abs(wrapRadians(h - lo));
            double dToHi = Math.abs(wrapRadians(h - hi));
            clamped = dToLo < dToHi ? lo : hi;
        }

        return wrapRadians(clamped);
    }

    private static Pose approachPose(Pose artifact, double approachHeading)
    {
        double backoff = ArtifactIntakePathGeneratorConstants.ApproachBackoffIn;
        double ax = artifact.x() - Math.cos(approachHeading) * backoff;
        double ay = artifact.y() - Math.sin(approachHeading) * backoff;

        if (nearWall(artifact)) {
            double minX = ArtifactIntakePathGeneratorConstants.AutoMinX;
            double maxX = ArtifactIntakePathGeneratorConstants.AutoMaxX;
            double minY = ArtifactIntakePathGeneratorConstants.AutoMinY;
            double maxY = ArtifactIntakePathGeneratorConstants.AutoMaxY;
            double r = ArtifactIntakePathGeneratorConstants.RobotMaximumRadius;

            if (artifact.x() >= maxX - r)
                ax = Math.min(ax, maxX - r);
            if (artifact.x() <= minX + r)
                ax = Math.max(ax, minX + r);
            if (artifact.y() >= maxY - r)
                ay = Math.min(ay, maxY - r);
            if (artifact.y() <= minY + r)
                ay = Math.max(ay, minY + r);

            if (ArtifactIntakePathGeneratorConstants.AutoConstrainToBox) {
                Pose clamped = wallFollowApproach(new Pose(ax, ay, approachHeading));
                ax = clamped.x();
                ay = clamped.y();
            }

            if (Math.hypot(ax - artifact.x(), ay - artifact.y()) < ArtifactIntakePathGeneratorConstants.ApproachMinBackoffIn) {
                double b = ArtifactIntakePathGeneratorConstants.ApproachMinBackoffIn;
                ax = artifact.x() - Math.cos(approachHeading) * b;
                ay = artifact.y() - Math.sin(approachHeading) * b;
                if (ArtifactIntakePathGeneratorConstants.AutoConstrainToBox) {
                    Pose clamped2 = wallFollowApproach(new Pose(ax, ay, approachHeading));
                    ax = clamped2.x();
                    ay = clamped2.y();
                }
            }
        }

        return new Pose(ax, ay, approachHeading);
    }

    private static double collisionCost(Pose a, Pose b, Pose futureArtifact) {
        if (futureArtifact == null) return 0.0;
        double clearance = ArtifactIntakePathGeneratorConstants.ArtifactClearanceIn;
        double halfW = ArtifactIntakePathGeneratorConstants.RobotWidthIn * 0.5;
        double halfL = ArtifactIntakePathGeneratorConstants.RobotLengthIn * 0.5;
        double radius = Math.max(clearance, Math.hypot(halfW, halfL));
        double d = distancePointToSegment(futureArtifact.x(), futureArtifact.y(), a.x(), a.y(), b.x(), b.y());
        if (d >= radius) return 0.0;
        return ArtifactIntakePathGeneratorConstants.CollisionPenalty * (1.0 + (radius - d));
    }

    private static double distancePointToSegment(double px, double py, double ax, double ay, double bx, double by) {
        double abx = bx - ax;
        double aby = by - ay;
        double apx = px - ax;
        double apy = py - ay;
        double ab2 = abx * abx + aby * aby;
        if (ab2 < 1e-9) return Math.hypot(apx, apy);
        double t = (apx * abx + apy * aby) / ab2;
        t = clamp(t, 0.0, 1.0);
        double cx = ax + abx * t;
        double cy = ay + aby * t;
        return Math.hypot(px - cx, py - cy);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}

