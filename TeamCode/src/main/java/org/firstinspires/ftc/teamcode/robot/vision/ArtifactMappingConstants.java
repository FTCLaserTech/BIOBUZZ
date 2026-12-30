package org.firstinspires.ftc.teamcode.robot.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;

@Configurable
public class ArtifactMappingConstants {
    @Sorter(sort = 0)
    public static double GridCellSizeIn = 4.0;

    @Sorter(sort = 1)
    public static double AssociationDistanceIn = 10.0;

    @Sorter(sort = 2)
    public static double MergeDistanceIn = 4.0;

    @Sorter(sort = 3)
    public static double Alpha = 0.1;

    @Sorter(sort = 4)
    public static int PruneAfterTicks = 40;

    @Sorter(sort = 5)
    public static int MaxBlobsSafetyCap = 200;

    @Sorter(sort = 6)
    public static int MaxPlannedIntakeTargets = 3;

    @Sorter(sort = 7)
    public static double PlannedPointDiameterIn = 2.0;

    @Sorter(sort = 8)
    public static double PlannedPathStrokeWidth = 1.0;

    @Sorter(sort = 20)
    public static boolean FilterDetectionsToArea = false;

    @Sorter(sort = 21)
    public static double DetectionMinX = -4;
    @Sorter(sort = 22)
    public static double DetectionMaxX = 148;
    @Sorter(sort = 23)
    public static double DetectionMinY = -4;
    @Sorter(sort = 24)
    public static double DetectionMaxY = 148;
}
