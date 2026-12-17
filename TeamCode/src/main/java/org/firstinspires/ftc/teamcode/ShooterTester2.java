package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Launcher;

//import dev.nextftc.control.geometry.PoseVelocity2d;
//import dev.nextftc.control.geometry.Vector2d;


@TeleOp(group = "A")
//@Disabled
public class ShooterTester2 extends OpMode
{
    private ElapsedTime runtime = new ElapsedTime();

    //private Launcher launcher;
    //private Intake intake;
    private Robot robot;

    public static double launcherRPMIncrement = 100.0;

    double targetLauncherRPM = 0.0;
    double storedlauncherVelocity = 2160.0;

    /*
     * Code to run ONCE when the driver hits INIT
     */
    @Override
    public void init()
    {
        //launcher = new Launcher(hardwareMap);
        //intake = new Intake(hardwareMap);
        robot = new Robot (hardwareMap);
    }


    /*
     * Code to run REPEATEDLY after the driver hits INIT, but before they hit START
     */
    @Override
    public void init_loop()
    {
        ;
    }

    /*
     * Code to run ONCE when the driver hits START
     */
    @Override
    public void start()
    {
        runtime.reset();
    }

    /*
     * Code to run REPEATEDLY after the driver hits START but before they hit STOP
     */
    @Override
    public void loop()
    {
        if (gamepad2.dpadDownWasPressed())
        {
            robot.flowerDown();
        }

        if(gamepad2.dpadUpWasPressed())
        {
            robot.flowerUP();
        }

        if (gamepad1.right_bumper)
        {
            robot.ballsIntake();
        }
        else if (gamepad1.right_trigger > 0)
        {
            robot.ballsShoot();
        }
        else if (gamepad1.left_trigger > 0)
        {
            robot.ballsOuttake();
        }
        else
        {
            robot.ballsStop();
        }

        // Set Launcher RPM
        if (gamepad1.dpadDownWasPressed())
        {
            targetLauncherRPM = targetLauncherRPM - launcherRPMIncrement;
        }
        if (gamepad1.dpadUpWasPressed())
        {
            targetLauncherRPM = targetLauncherRPM + launcherRPMIncrement;
        }
        robot.setLauncherTargetRPM(targetLauncherRPM);
        targetLauncherRPM = robot.getLauncherTargetRPM();

        // Set Launcher On/Off
        if (gamepad1.xWasPressed())
        {
            if(targetLauncherRPM == 0.0)
            {
                targetLauncherRPM = storedlauncherVelocity;
            }
            else
            {
                storedlauncherVelocity = targetLauncherRPM;
                targetLauncherRPM = 0.0;
            }
        }

        double motorPower = robot.updateLauncher();

        // recalc and update the launcher speed each time through the loop
        telemetry.addLine("X: On/Off ");
        telemetry.addLine("Dpad Up/Down: Faster/Slower");
        telemetry.addData("Launcher Target Speed: ", targetLauncherRPM);
        telemetry.addData("Launcher Actual Speed: ", robot.getLauncherActualRPM());
        telemetry.addData("Launcher Actual Speed Avg: ", robot.getLauncherActualRPMAverage());
        telemetry.addData("Launcher Motor Power: ", motorPower);
        //telemetry.addData("Launcher 1 TPS: ", launcher.launcher1TPS);
        //telemetry.addData("Launcher 2 TPS: ", launcher.launcher2TPS);

        telemetry.update();
    }

    /*
     * Code to run ONCE after the driver hits STOP
     */
    @Override
    public void stop()
    {
        ;
    }
}
