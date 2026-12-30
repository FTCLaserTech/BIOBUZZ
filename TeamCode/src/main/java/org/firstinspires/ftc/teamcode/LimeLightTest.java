package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
@TeleOp
public class LimeLightTest extends OpMode
// Measure these on YOUR robot (Step 1)

{
    private static final double LIMELIGHT_HEIGHT_INCHES = 10.75;
    private static final double POLLEN_RADIUS_INCHES = 1.5;
    private static final double MOUNT_ANGLE_DEGREES = 0.0;

    private Limelight3A limelight3A;
    @Override
    public void init() {
        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");
        limelight3A.pipelineSwitch(0);
    }

    @Override
    public void start(){
        limelight3A.start();

    }
    @Override
    public void loop ()
    {
        LLResult llResult = limelight3A.getLatestResult();
        LLStatus status = limelight3A.getStatus();
        telemetry.addData("Name", "%s",
                status.getName());
        telemetry.addData("LL", "Temp: %.1fC, CPU: %.1f%%, FPS: %d",
                status.getTemp(), status.getCpu(),(int)status.getFps());
        telemetry.addData("Pipeline", "Index: %d, Type: %s",
                status.getPipelineIndex(), status.getPipelineType());

        if ( llResult != null && llResult.isValid())
        {
            double tx = llResult.getTx();
            double ty = llResult.getTy();
            double ta = llResult.getTa();
            telemetry.addData("Target X offset", tx);
            telemetry.addData("Target Y offset", llResult.getTy());
            telemetry.addData("Target area offset", llResult.getTa());


            double angleRad = Math.toRadians(MOUNT_ANGLE_DEGREES + ty);
            double distanceInches = (POLLEN_RADIUS_INCHES - LIMELIGHT_HEIGHT_INCHES) / Math.tan(angleRad);

        }
        else
        {
            telemetry.addLine("No pollen found");
        }
        telemetry.update();
    }
}
