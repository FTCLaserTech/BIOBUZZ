package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.auto.AutoCommands;
import org.firstinspires.ftc.teamcode.auto.AutoPositions;
import org.firstinspires.ftc.teamcode.helpers.Storage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.AutoAim;

@Autonomous
public class FirstShot_Solo extends OpMode
{
    private Follower follower;
    private Robot robot;
    private CameraFunctions cameraFunctions;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private AutoPositions autoPositions;
    private AutoAim autoAim;

    @Override
    public void init()
    {
        Storage.opMode = this;
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        robot = new Robot(hardwareMap);
        cameraFunctions = new CameraFunctions(hardwareMap);
        cameraFunctions.stopStreaming();
        autoPositions = new AutoPositions(poseFactory);
        autoAim = new AutoAim();

    }

    @Override
    public void init_loop()
    {
        // select the color
        telemetry.addLine("X to switch color");
        telemetry.addData("Color: ", robot.teamColor);
        if(gamepad1.xWasPressed())
        {
            if(robot.teamColor == Robot.TeamColor.BLUE)
                robot.teamColor = Robot.TeamColor.RED;
            else
                robot.teamColor = Robot.TeamColor.BLUE;
        }

        // turn on/off streaming and check the hive position if on
        if(cameraFunctions.isStreamingOn())
        {
            telemetry.addLine("Y to turn OFF streaming");
            telemetry.addData("Hive Position: ", cameraFunctions.checkHivePosition(robot.teamColor));
            if(gamepad1.yWasPressed())
            {
                cameraFunctions.stopStreaming();
            }
        }
        else
        {
            telemetry.addLine("Y to turn ON streaming");
            if(gamepad1.yWasPressed())
            {
                cameraFunctions.resumeStreaming();
            }
        }

        if (gamepad1.right_trigger > 0)
        {
            robot.ballsShoot();
        }
        else if (gamepad1.left_trigger > 0)
        {
            robot.ballsIntake();
        }
        else if (gamepad1.left_bumper)
        {
            robot.ballsOuttake();
        }
        else
        {
            robot.ballsStop();
        }

        telemetry.update();
    }


    /*
    EnumMap<CameraFunctions.HivePosition, Command> hiveCases = new EnumMap<>(CameraFunctions.HivePosition.class);
    hiveCases.put(CameraFunctions.HivePosition.SCORING, stayshoot);
    hiveCases.put(CameraFunctions.HivePosition.NA, underHive);
    hiveCases.put(CameraFunctions.HivePosition.AUDIENCE, underHive);

     */

    enum AutoStates
    {START, UNDER_HIVE, STAY_SHOOT, STAY_SHOOT2, UNDER_HIVE2};
    AutoStates currentState = AutoStates.START;
    public void checkAutoState()
    {
        switch (currentState)
        {
            case START:
                if(!follower.isBusy())
                {
                    CameraFunctions.HivePosition position = cameraFunctions.checkHivePosition(robot.teamColor);
                    AutoCommands.HiveUpDown upDown = AutoCommands.nextCommand(AutoCommands.HiveSide.FIRSTTILT, position,
                            AutoCommands.shoot2_FirstSide(follower, robot),
                            AutoCommands.underHive(follower, robot));
                    if(upDown == AutoCommands.HiveUpDown.UP)
                        currentState = AutoStates.STAY_SHOOT;
                    else
                        currentState = AutoStates.UNDER_HIVE;
                }
                break;
            case UNDER_HIVE:
                // there is no further action
                break;
            case STAY_SHOOT:
                if(!follower.isBusy())
                {
                    CameraFunctions.HivePosition position = cameraFunctions.checkHivePosition(robot.teamColor);
                    AutoCommands.HiveUpDown upDown = AutoCommands.nextCommand(AutoCommands.HiveSide.FIRSTTILT, position,
                            AutoCommands.shoot3_FirstSide(follower, robot),
                            AutoCommands.underHive2(follower, robot));
                    if(upDown == AutoCommands.HiveUpDown.UP)
                        currentState = AutoStates.STAY_SHOOT2;
                    else
                        currentState = AutoStates.UNDER_HIVE2;
                }
                break;
            case STAY_SHOOT2:
                break;
            case UNDER_HIVE2:
                break;
        }
    }


    @Override
    public void start()

    {
        cameraFunctions.resumeStreaming();

        follower.setPose(autoPositions.firstShotStart);
        follower.update();
        schedule(AutoCommands.firstSequenceScoring(follower, robot));

        robot.setLauncherTargetRPM(AutoCommands.launcherAutoSpeed);

    }
    //CameraFunctions.HivePosition hivePosition = CameraFunctions.HivePosition.NA;

    @Override
    public void loop()
    {
        CameraFunctions.HivePosition hivePosition = cameraFunctions.checkHivePosition(robot.teamColor);
        telemetry.addData("Hive Position: ", hivePosition);

        // recalc and update the launcher speed each time through the loop
        robot.updateLauncher();
        telemetry.addData("Launcher Target Speed: ", robot.getLauncherTargetRPM());
        telemetry.addData("Launcher Actual Speed: ", robot.getLauncherActualRPM());

        follower.update();
        Scheduler.execute();
        checkAutoState();

        double turretAngle = Math.toDegrees(autoAim.calcTurretPosition(follower, robot.getBallVelocity()));
        robot.setTurretTargetPositionDegrees(turretAngle);
        robot.updateTurret();
        //cameraFunctions.checkHivePosition(robot.teamColor);
        // add your other methods needed in the loop here

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());

        telemetry.update();
    }

    @Override
    public void stop()
    {
        Storage.storedPose = follower.pose();
        cameraFunctions.closeCamera();
    }
}