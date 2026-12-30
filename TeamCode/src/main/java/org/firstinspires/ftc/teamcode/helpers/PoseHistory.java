package org.firstinspires.ftc.teamcode.helpers;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import java.util.ArrayList;
import java.util.List;

public class PoseHistory {
    private final Follower follower;
    private final List<Double> xPositions = new ArrayList<>();
    private final List<Double> yPositions = new ArrayList<>();

    public PoseHistory(Follower follower) {
        this.follower = follower;
    }

    public void update() {
        Pose current = follower.pose();
        xPositions.add(current.x());
        yPositions.add(current.y());
    }

    public double[] getXPositionsArray() {
        return xPositions.stream().mapToDouble(Double::doubleValue).toArray();
    }

    public double[] getYPositionsArray() {
        return yPositions.stream().mapToDouble(Double::doubleValue).toArray();
    }
}
