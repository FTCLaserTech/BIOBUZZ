package org.firstinspires.ftc.teamcode.robot.vision;

import com.bylazar.field.Style;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.pedro.DrawingUtil;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

public class ArtifactMapping {

    // Tunables live in ArtifactMappingConstants now.

    private int tick = 0;
    private long nextBlobId = 1;

    private static class Blob {
        final long id;
        Pose pose;
        int seen;
        int lastUpdatedTick;
        double weight; // accumulated "confidence" weight (bounded by pruning)

        Blob(long id, Pose pose, int tick, double w) {
            this.id = id;
            this.pose = pose;
            this.seen = 1;
            this.lastUpdatedTick = tick;
            this.weight = w;
        }
    }

    /**
     * Small DTO for field telemetry rendering (pose + age/confidence).
     */
    public static class BlobSnapshot {
        public final Pose pose;
        /**
         * 0 => updated this tick; larger => older.
         */
        public final int ageTicks;
        public final double weight;
        public final int seen;

        BlobSnapshot(Pose pose, int ageTicks, double weight, int seen) {
            this.pose = pose;
            this.ageTicks = ageTicks;
            this.weight = weight;
            this.seen = seen;
        }
    }

    /**
     * Spatial hash: cellKey -> list of blob indices currently in that cell.
     */
    private final HashMap<Long, ArrayList<Integer>> grid = new HashMap<>();
    private final ArrayList<Blob> blobs = new ArrayList<>();

    /**
     * Preferred update: uses {@link ArtifactDetection#getFieldPose(Pose)} to get FIELD coordinates
     * and updates the blob map in the field frame.
     */
    public void addDetections(Pose robotPose, List<ArtifactDetection> detections) {
        if (robotPose == null) {
            // Fallback when robot pose isn't available.
            addDetections(detections instanceof ArrayList ? (ArrayList<ArtifactDetection>) detections : new ArrayList<>(detections));
            return;
        }

        tick++;
        rebuildGrid();

        if (detections != null && !detections.isEmpty()) {
            for (ArtifactDetection detection : detections) {
                if (detection == null || detection.projection == null)
                    continue;

                // Convert detection to field pose (this is what we store/cluster/draw).
                Pose fieldP = detection.getFieldPose(robotPose);
                if (fieldP == null) continue;
                if (ArtifactMappingConstants.FilterDetectionsToArea && !withinDetectionArea(fieldP)) continue;

                double w = confidenceWeight(detection);

                int bestIdx = findNearestBlobIndex(fieldP);
                double gate2 = ArtifactMappingConstants.AssociationDistanceIn * ArtifactMappingConstants.AssociationDistanceIn;

                if (bestIdx >= 0) {
                    Blob b = blobs.get(bestIdx);
                    double dx = fieldP.x() - b.pose.x();
                    double dy = fieldP.y() - b.pose.y();
                    double d2 = dx * dx + dy * dy;

                    if (d2 <= gate2) {
                        double a = clamp(
                                ArtifactMappingConstants.Alpha * (0.75 + 0.25 * clamp01(w)),
                                0.02,
                                0.5
                        );
                        b.pose = emaPose(b.pose, fieldP, a);
                        b.seen++;
                        b.lastUpdatedTick = tick;
                        b.weight = b.weight * (1.0 - 0.05) + w;
                        continue;
                    }
                }

                if (blobs.size() < ArtifactMappingConstants.MaxBlobsSafetyCap) {
                    blobs.add(new Blob(nextBlobId++, fieldP, tick, w));
                }
            }
        }

        mergeNearbyBlobs();
        pruneStale();
    }

    /**
     * Legacy update: uses {@link ArtifactDetection#projection} directly.
     * Only use this if you know projection is already field-frame.
     */
    @Deprecated
    public void addDetections(ArrayList<ArtifactDetection> detections) {
        tick++;
        rebuildGrid();

        if (detections != null && !detections.isEmpty()) {
            for (ArtifactDetection detection : detections) {
                if (detection == null || detection.projection == null)
                    continue;

                Pose p = detection.projection;
                if (ArtifactMappingConstants.FilterDetectionsToArea && !withinDetectionArea(p)) continue;
                double w = confidenceWeight(detection);

                int bestIdx = findNearestBlobIndex(p);
                double gate2 = ArtifactMappingConstants.AssociationDistanceIn * ArtifactMappingConstants.AssociationDistanceIn;

                if (bestIdx >= 0) {
                    Blob b = blobs.get(bestIdx);
                    double dx = p.x() - b.pose.x();
                    double dy = p.y() - b.pose.y();
                    double d2 = dx * dx + dy * dy;

                    if (d2 <= gate2) {
                        // Update blob; slightly increase alpha when confidence is high so it converges faster.
                        double a = clamp(
                                ArtifactMappingConstants.Alpha * (0.75 + 0.25 * clamp01(w)),
                                0.02,
                                0.5
                        );
                        b.pose = emaPose(b.pose, p, a);
                        b.seen++;
                        b.lastUpdatedTick = tick;
                        b.weight = b.weight * (1.0 - 0.05) + w; // tiny decay to keep weight bounded
                        continue;
                    }
                }

                // No match => create new blob, but keep overall growth bounded.
                if (blobs.size() < ArtifactMappingConstants.MaxBlobsSafetyCap) {
                    blobs.add(new Blob(nextBlobId++, p, tick, w));
                }
            }
        }

        // Merge, prune.
        mergeNearbyBlobs();
        pruneStale();
    }

    /**
     * @return Immutable list of blob poses (each blob is an averaged / smoothed artifact location).
     */
    public List<Pose> getBlobPoses() {
        if (blobs.isEmpty()) return Collections.emptyList();
        ArrayList<Pose> out = new ArrayList<>(blobs.size());
        for (Blob b : blobs) out.add(b.pose);
        return Collections.unmodifiableList(out);
    }

    /**
     * @return Immutable list of snapshots with pose + age so callers can fade old blobs.
     */
    public List<BlobSnapshot> getBlobSnapshots() {
        if (blobs.isEmpty()) return Collections.emptyList();
        ArrayList<BlobSnapshot> out = new ArrayList<>(blobs.size());
        for (Blob b : blobs) {
            int age = Math.max(0, tick - b.lastUpdatedTick);
            out.add(new BlobSnapshot(b.pose, age, b.weight, b.seen));
        }
        return Collections.unmodifiableList(out);
    }

    public int getBlobCount() {
        return blobs.size();
    }

    /**
     * Clears all blob state.
     */
    public void reset() {
        blobs.clear();
        grid.clear();
        tick = 0;
        nextBlobId = 1;
    }

    /**
     * Backwards-compatible helper: returns the "most confident" blob (highest weight, ties => most seen).
     */
    public Pose getAverageArtifactPose() {
        if (blobs.isEmpty()) return null;
        Blob best = blobs.get(0);
        for (int i = 1; i < blobs.size(); i++) {
            Blob b = blobs.get(i);
            if (b.weight > best.weight || (b.weight == best.weight && b.seen > best.seen)) {
                best = b;
            }
        }
        return best.pose;
    }

    /**
     * Draw ONLY the blob mapping state to the field overlay.
     * <p>
     * Notes:
     * - The Style constructor's 3rd parameter is stroke width (not alpha), so fading is done via rgba().
     */
    public void renderBlobsToFieldTelemetry() {
        // Blobs (larger, fading by age).
        for (BlobSnapshot blob : getBlobSnapshots()) {
            double age01 = Math.min(1.0, blob.ageTicks / (double) Math.max(1, ArtifactMappingConstants.PruneAfterTicks));
            double opacity = 0.75 * (1.0 - age01) + 0.05;

            String fill = rgba("#00D1FF", opacity);
            String stroke = rgba("#00D1FF", Math.min(1.0, opacity + 0.15));

            DrawingUtil.drawCircle(
                    blob.pose.x(),
                    blob.pose.y(),
                    VisionConstants.ArtifactMarkerDiameter * 1.75,
                    new Style(fill, stroke, 2.0)
            );
        }
    }

    /**
     * Pick the most likely blobs right now.
     * <p>
     * Score heavily favors blobs with more accumulated weight, and lightly favors recently-updated blobs.
     */
    public List<BlobSnapshot> getTopBlobSnapshots(int maxCount) {
        if (maxCount <= 0 || blobs.isEmpty())
            return Collections.emptyList();

        ArrayList<BlobSnapshot> all = new ArrayList<>();
        for (Blob b : blobs) {
            int age = Math.max(0, tick - b.lastUpdatedTick);
            all.add(new BlobSnapshot(b.pose, age, b.weight, b.seen));
        }

        all.sort((a, b) -> Double.compare(scoreSnapshot(b), scoreSnapshot(a)));
        if (all.size() <= maxCount)
            return Collections.unmodifiableList(all);
        return Collections.unmodifiableList(new ArrayList<>(all.subList(0, maxCount)));
    }

    private static double scoreSnapshot(BlobSnapshot s) {
        // Newer is better. age=0 => factor 1.0; age=pruneAfterTicks => factor ~0.3.
        // Since pruneAfterTicks is instance data, we approximate with 30 here and rely on weight primarily.
        double ageFactor = 1.0 / (1.0 + (s.ageTicks / 10.0));
        return s.weight * 10.0 + s.seen * 0.25 + ageFactor;
    }

    // Intake path planning moved to ArtifactIntakePathPlanner.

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

    // --------------------------- internals ---------------------------

    private void pruneStale() {
        for (int i = blobs.size() - 1; i >= 0; i--) {
            if (tick - blobs.get(i).lastUpdatedTick > ArtifactMappingConstants.PruneAfterTicks) {
                blobs.remove(i);
            }
        }
    }

    private void rebuildGrid() {
        grid.clear();
        if (blobs.isEmpty()) return;

        for (int i = 0; i < blobs.size(); i++) {
            Pose p = blobs.get(i).pose;
            long key = cellKey(cellX(p.x()), cellY(p.y()));
            grid.computeIfAbsent(key, k -> new ArrayList<>()).add(i);
        }
    }

    private int findNearestBlobIndex(Pose p) {
        if (blobs.isEmpty()) return -1;

        int cx = cellX(p.x());
        int cy = cellY(p.y());

        int bestIdx = -1;
        double bestDist2 = Double.POSITIVE_INFINITY;

        // Search current cell + 8 neighbors.
        for (int dxCell = -1; dxCell <= 1; dxCell++) {
            for (int dyCell = -1; dyCell <= 1; dyCell++) {
                long key = cellKey(cx + dxCell, cy + dyCell);
                ArrayList<Integer> idxs = grid.get(key);
                if (idxs == null) continue;

                for (int idx : idxs) {
                    Blob b = blobs.get(idx);
                    double dx = p.x() - b.pose.x();
                    double dy = p.y() - b.pose.y();
                    double d2 = dx * dx + dy * dy;
                    if (d2 < bestDist2) {
                        bestDist2 = d2;
                        bestIdx = idx;
                    }
                }
            }
        }

        return bestIdx;
    }

    private void mergeNearbyBlobs() {
        if (blobs.size() < 2) return;

        double merge2 = ArtifactMappingConstants.MergeDistanceIn * ArtifactMappingConstants.MergeDistanceIn;

        // Rebuild grid because blob positions may have changed.
        rebuildGrid();

        boolean mergedAny;
        int guard = 0;
        do {
            mergedAny = false;
            guard++;
            if (guard > 5)
                break; // safety: avoid long loops if something pathological happens

            outer:
            for (int i = 0; i < blobs.size(); i++) {
                Blob a = blobs.get(i);
                int cx = cellX(a.pose.x());
                int cy = cellY(a.pose.y());

                for (int dxCell = -1; dxCell <= 1; dxCell++) {
                    for (int dyCell = -1; dyCell <= 1; dyCell++) {
                        ArrayList<Integer> idxs = grid.get(cellKey(cx + dxCell, cy + dyCell));
                        if (idxs == null) continue;

                        for (int jIdx = 0; jIdx < idxs.size(); jIdx++) {
                            int j = idxs.get(jIdx);
                            if (j <= i || j >= blobs.size())
                                continue;

                            Blob b = blobs.get(j);
                            double dx = a.pose.x() - b.pose.x();
                            double dy = a.pose.y() - b.pose.y();
                            double d2 = dx * dx + dy * dy;

                            if (d2 <= merge2) {
                                // Merge b into a (weighted average by weight, fallback to seen).
                                double wa = Math.max(1e-3, a.weight);
                                double wb = Math.max(1e-3, b.weight);
                                double wSum = wa + wb;

                                double x = (a.pose.x() * wa + b.pose.x() * wb) / wSum;
                                double y = (a.pose.y() * wa + b.pose.y() * wb) / wSum;

                                // For heading: blend angles using shortest-path diff.
                                double h = blendAngle(a.pose.heading(), b.pose.heading(), wb / wSum);

                                a.pose = new Pose(x, y, h);
                                a.seen += b.seen;
                                a.weight = wa + wb;
                                a.lastUpdatedTick = Math.max(a.lastUpdatedTick, b.lastUpdatedTick);

                                blobs.remove(j);

                                // grid indices are now invalid; rebuild and restart.
                                rebuildGrid();
                                mergedAny = true;
                                break outer;
                            }
                        }
                    }
                }
            }
        } while (mergedAny);
    }

    private int cellX(double xIn) {
        return (int) Math.floor(xIn / ArtifactMappingConstants.GridCellSizeIn);
    }

    private int cellY(double yIn) {
        return (int) Math.floor(yIn / ArtifactMappingConstants.GridCellSizeIn);
    }

    private static long cellKey(int cx, int cy) {
        // Pack two signed 32-bit ints into one long.
        return (((long) cx) << 32) ^ (cy & 0xffffffffL);
    }

    private static Pose emaPose(Pose current, Pose measurement, double a) {
        double x = lerp(current.x(), measurement.x(), a);
        double y = lerp(current.y(), measurement.y(), a);
        double h = lerpAngle(current.heading(), measurement.heading(), a);
        return new Pose(x, y, h);
    }

    private static double lerp(double from, double to, double t) {
        return from + (to - from) * t;
    }

    private static double wrapRadians(double r) {
        while (r <= -Math.PI) r += 2.0 * Math.PI;
        while (r > Math.PI) r -= 2.0 * Math.PI;
        return r;
    }

    private static double lerpAngle(double from, double to, double t) {
        double diff = wrapRadians(to - from);
        return wrapRadians(from + diff * t);
    }

    private static double blendAngle(double from, double to, double t) {
        return lerpAngle(from, to, t);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private static double clamp01(double v) {
        return clamp(v, 0.0, 1.0);
    }

    private static double confidenceWeight(ArtifactDetection d) {
        // Favor confidence, but don’t let huge targetArea dominate.
        double c = d.confidence;
        double a = d.targetArea;
        double areaTerm = Math.sqrt(Math.max(0.0, a));
        return clamp01(0.85 * c + 0.15 * clamp01(areaTerm / 2.0));
    }

    private static double dist(Pose a, Pose b) {
        double dx = a.x() - b.x();
        double dy = a.y() - b.y();
        return Math.hypot(dx, dy);
    }

    private static boolean withinDetectionArea(Pose p) {
        double x = p.x();
        double y = p.y();
        return x >= ArtifactMappingConstants.DetectionMinX
                && x <= ArtifactMappingConstants.DetectionMaxX
                && y >= ArtifactMappingConstants.DetectionMinY
                && y <= ArtifactMappingConstants.DetectionMaxY;
    }
}
