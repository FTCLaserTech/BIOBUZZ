package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.helpers.Storage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.AutoAim;
import org.firstinspires.ftc.teamcode.robot.FlowerFlipper;
import org.firstinspires.ftc.teamcode.robot.Lights;

import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

//import dev.nextftc.control.geometry.PoseVelocity2d;
//import dev.nextftc.control.geometry.Vector2d;


@TeleOp(group = "A")
public class BasicTeleOp extends OpMode
{
    private ElapsedTime runtime = new ElapsedTime();
    private Follower follower;
    private Robot robot;
    private CameraFunctions cameraFunctions;
    private AutoAim autoAim;

    enum AutoManual {AUTO, MANUAL};
    AutoManual autoManual = AutoManual.AUTO;

    double stickForward;
    double stickSideways;
    double stickRotate;
    double speedMultiplier = 1.0;
    double rotationMultiplier = 1.0;

    double turretAngle = 0.0;

    double targetLauncherRPM = 2160.0;
    double storedlauncherRPM = 2160.0;
    boolean launcherOn = true;


    /*
     * Code to run ONCE when the driver hits INIT
     */
    @Override
    public void init()
    {
        Storage.opMode = this;
        //telemetry.addData("Status", "Initializing");

        follower = Constants.create(hardwareMap);
        robot = new Robot(hardwareMap);
        cameraFunctions = new CameraFunctions(hardwareMap);
        autoAim = new AutoAim();

        follower.setPose(Storage.storedPose);
        follower.update();

        robot.teamColor = Storage.teamColor;
        if(robot.teamColor == Robot.TeamColor.RED)
            robot.setLights(Lights.LightColors.RED);
        else
            robot.setLights(Lights.LightColors.BLUE);
        /*
        if (extras.teamColor == ExtraOpModeFunctions.TeamColor.RED)
        {
            extras.lights.setLightColor(ExtraOpModeFunctions.Lights.Light_Red);
            extras.pattern = RevBlinkinLedDriver.BlinkinPattern.RED;
            extras.blinkinLedDriver.setPattern(extras.pattern);        }
        else
        {
            extras.lights.setLightColor(ExtraOpModeFunctions.Lights.Light_Blue);
            extras.pattern = RevBlinkinLedDriver.BlinkinPattern.BLUE;
            extras.blinkinLedDriver.setPattern(extras.pattern);
        }
        */
    }

    /*
     * Code to run REPEATEDLY after the driver hits INIT, but before they hit START
     */
    @Override
    public void init_loop()
    {
        // select the color
        telemetry.addLine("X to switch color");
        telemetry.addData("Color: ", robot.teamColor);
        if(gamepad1.aWasPressed())
        {
            if(robot.teamColor == Robot.TeamColor.BLUE)
            {
                robot.teamColor = Robot.TeamColor.RED;
                robot.setLights(Lights.LightColors.RED);
            }
            else
            {
                robot.teamColor = Robot.TeamColor.BLUE;
                robot.setLights(Lights.LightColors.BLUE);
            }
        }

        // turn on/off streaming and check the hive position if on
        if(cameraFunctions.isStreamingOn())
        {
            telemetry.addLine("Y to turn OFF AprilTag check");
            telemetry.addData("Hive Position: ", cameraFunctions.checkHivePosition(robot.teamColor));
            if(gamepad2.dpadUpWasPressed())
            {
                cameraFunctions.stopStreaming();
            }
        }
        else
        {
            telemetry.addLine("Y to turn ON AprilTag check");
            if(gamepad2.dpadDownWasPressed())
            {
                cameraFunctions.resumeStreaming();
            }
        }

        telemetry.addData("GP2 left bumper to switch Auto/Manual: ", autoManual);
        if(gamepad2.leftBumperWasPressed())
        {
            if(autoManual == AutoManual.AUTO)
                autoManual = AutoManual.MANUAL;
            else
                autoManual = AutoManual.AUTO;
        }

        telemetry.update();
    }

    /*
     * Code to run ONCE when the driver hits START
     */
    @Override
    public void start()
    {
        runtime.reset();

        //extras.setLauncherTargetSpeed(500);
    }

    /*
     * Code to run REPEATEDLY after the driver hits START but before they hit STOP
     */
    @Override
    public void loop()
    {
        telemetry.addData("Team Color: ", robot.teamColor);

        /*
        Drive
        */
        stickForward = gamepad1.left_stick_y * speedMultiplier;
        stickSideways = gamepad1.left_stick_x * speedMultiplier;
        stickRotate = gamepad1.right_stick_x*Math.abs(gamepad1.right_stick_x);
        if(true) // false = robot centric; true = field centric
        { // field centric
            DrivePowers powers = ManualDrive.fieldCentric(
                    -stickForward,
                    -stickSideways,
                    -stickRotate,
                    follower.pose().heading()
            );
            follower.manual(powers);
            follower.update();
        }
        else
        { // robot centric
            follower.manual(-stickForward, -stickSideways, -stickRotate);
            follower.update();
        }
        Pose currentPose = follower.pose();
        telemetry.addLine(String.format("robot Position: %6.3f, %6.3f, %6.3f", currentPose.x(), currentPose.y(),Math.toDegrees(currentPose.heading())));

        telemetry.addData("GP2 left bumper to switch Auto/Manual: ", autoManual);
        if(gamepad2.leftBumperWasPressed())
        {
            if(autoManual == AutoManual.AUTO)
                autoManual = AutoManual.MANUAL;
            else
                autoManual = AutoManual.AUTO;
        }

        /*
        Launcher
        */
        //if(autoManual == AutoManual.MANUAL)
        if(true)
        {
            if (gamepad1.dpadDownWasPressed())
            {
                targetLauncherRPM = robot.getLauncherTargetRPM() - 25.0;
            }
            if (gamepad1.dpadUpWasPressed())
            {
                targetLauncherRPM = robot.getLauncherTargetRPM() + 25.0;
            }
        }
        else // auto launcher
        {
            targetLauncherRPM = autoAim.calcLauncherSpeed(0.0,0.0);
        }
        // launcher  on/off
        if (gamepad1.xWasPressed())
        {
            if (robot.getLauncherTargetRPM() == 0.0)
             {
                targetLauncherRPM = storedlauncherRPM;
                launcherOn = true;
            }
            else
            {
                launcherOn = false;
                storedlauncherRPM = robot.getLauncherTargetRPM();
            }
        }
        // recalc and update the launcher speed each time through the loop
        if(launcherOn == false)
        {
            targetLauncherRPM = 0.0;
        }
        robot.setLauncherTargetRPM(targetLauncherRPM);
        robot.updateLauncher();
        telemetry.addData("Launcher Target RPM: ", robot.getLauncherTargetRPM());
        telemetry.addData("Launcher Actual RPM: ", robot.getLauncherActualRPM());

        /*
        Turret
        */
        if(autoManual == AutoManual.MANUAL)
        {
            // use gp2 joystick to set turret position?
            turretAngle = turretAngle + gamepad2.left_stick_y * 3;
            if (turretAngle > 180.0)
            {
                turretAngle = 180.0;
            }
            else if (turretAngle < -180.0)
            {
                turretAngle = -180.0;
            }
            telemetry.addData("turret Angle",turretAngle);
            robot.setTurretTargetPositionDegrees(turretAngle);
        }
        else // auto turret
        {
            turretAngle = Math.toDegrees(autoAim.calcTurretPosition(follower, robot.getBallVelocity()));
            robot.setTurretTargetPositionDegrees(turretAngle);
        }
        robot.updateTurret();

        /*
        Intake and Ballstop
        */

        if (gamepad1.yWasPressed())
        {
            if(robot.getFlowerFlipperState() == FlowerFlipper.FlowerFlipperState.UP)
            {
                robot.flowerDown();
            }
            else
            {
                robot.flowerUP();
            }
        }

        if (gamepad1.right_trigger > 0)
        {
            robot.ballsShoot();
            speedMultiplier = 0.5;
        }
        else if (gamepad1.left_trigger > 0)
        {
            robot.ballsIntake();
            speedMultiplier = 1.0;
        }
        else if (gamepad1.left_bumper)
        {
            robot.ballsOuttake();
            speedMultiplier = 1.0;
        }
        else
        {
            robot.ballsStop();
            speedMultiplier = 1.0;
        }

        if(gamepad2.aWasPressed())
        {
            switch(Storage.robotType)
            {
                case THB:
                    follower.setPose(new Pose(10.672,8.703,Math.toRadians(180.0)));
                    break;
                case BIOBUZZ:
                    follower.setPose(new Pose(11.9,137.6,Math.toRadians(180.0)));
                    break;
            }
        }
        if(gamepad2.bWasPressed())
        {
            switch(Storage.robotType)
            {
                case THB:
                    follower.setPose(new Pose(10.462, 136.624, Math.toRadians(180.0)));
                    break;
                case BIOBUZZ:
                    follower.setPose(new Pose(10.4, 8.3, Math.toRadians(180.0)));
                    break;
            }
        }
        if(gamepad2.rightBumperWasPressed())
        {
            follower.setPose(new Pose(72.0, 72.0, Math.toRadians(180.0)));
        }
        /*
        if(gamepad2.xWasPressed())
        {
            follower.setPose(new Pose(0.0,0.0,Math.toRadians(180.0)));
        }
        if(gamepad2.yWasPressed())
        {
            follower.setPose(new Pose(0.0,144.0, Math.toRadians(180.0)));
        }
        */

        //telemetry.addData("Launcher On: ", launcherOn);

        //telemetry.addData("launcher target velocity: ", launcherVelocity);
        //telemetry.addData("launcher1 velocity: ", extras.launcher1.getVelocity());
        //telemetry.addData("launcher2 velocity: ", extras.launcher2.getVelocity());
        telemetry.update();
    }

    /*
     * Code to run ONCE after the driver hits STOP
     */
    @Override
    public void stop()
    {
        cameraFunctions.closeCamera();
    }
}
