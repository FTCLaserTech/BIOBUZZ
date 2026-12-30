package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;
import org.firstinspires.ftc.teamcode.robot.Ballstop;
import org.firstinspires.ftc.teamcode.robot.FlowerFlipper;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Launcher;
import org.firstinspires.ftc.teamcode.robot.Lights;
import org.firstinspires.ftc.teamcode.robot.Turret;
import org.firstinspires.ftc.teamcode.robot.vision.LimelightVision;

//import dev.nextftc.control.feedforward.SimpleFeedforward;
//import dev.nextftc.control.feedback.PIDController;

@Configurable
public class Robot
{
    //public HardwareMap hm = null;

    public enum RobotStartPosition {STRAIGHT, LEFT, RIGHT};
    public enum TeamColor{RED,BLUE};
    private static TeamColor teamColor = TeamColor.BLUE;

    public static final double PI = 3.14159265;

    private static Launcher launcher;
    private static Intake intake;
    private static Ballstop ballStop;
    private static FlowerFlipper flowerFlipper;
    private static Turret turret;
    public static LimelightVision vision;
    public DigitalChannel beamBreak1a;
    public DigitalChannel beamBreak1b;
    public DigitalChannel beamBreak2a;
    public DigitalChannel beamBreak2b;
    public DigitalChannel beamBreak3a;
    public DigitalChannel beamBreak3b;
    public Lights lights;


    public Robot(HardwareMap hardwareMap)
    {
        //hm = hardwareMap;

        launcher = new Launcher(hardwareMap);
        intake = new Intake(hardwareMap);
        ballStop = new Ballstop(hardwareMap);
        flowerFlipper = new FlowerFlipper(hardwareMap);
        turret = new Turret(hardwareMap);
        vision = new LimelightVision(hardwareMap);
        lights = new Lights(hardwareMap);
    }


    public void setTurretTargetPositionDegrees(double turretTargetPositionDegrees)
    {
        turret.setTurretTargetPositionDegrees(turretTargetPositionDegrees);
    }

    public void updateTurret ()
    {
        turret.updateTurret();
    }

    public void ballsIntake()
    {
        ballStop.ballStopOn();
        intake.setIntake(Intake.IntakeStates.FORWARD);
    }
    public void ballsOuttake()
    {
        ballStop.ballStopOff();
        intake.setIntake(Intake.IntakeStates.REVERSE);
    }

    public void ballsShoot()
    {
        intake.setIntake(Intake.IntakeStates.FORWARD_SLOW);
        ballStop.ballStopOff();
    }
    public void ballsStop()
    {
        ballStop.ballStopOn();
        intake.setIntake(Intake.IntakeStates.OFF);
    }

    public void flowerUP()
    {
        flowerFlipper.flipperUP();
        //intake.setIntake(Intake.IntakeStates.FORWARD);
    }

    public void flowerDown()
    {
        flowerFlipper.flipperDown();
        //intake.setIntake(Intake.IntakeStates.REVERSE);
    }

    public static FlowerFlipper.FlowerFlipperState getFlowerFlipperState()
    {
        return flowerFlipper.getCurrentflowerFlipperState();
    }

    public double getLauncherTargetRPM()
    {
        return(launcher.getLauncherTargetRPM());
    }

    public void setLauncherTargetRPM(double launcherSpeed)
    {
        launcher.setLauncherTargetRPM(launcherSpeed);
    }

    public double getLauncherActualRPM()
    {
        return(launcher.getLauncherActualRPM());
    }

    public double getLauncherActualRPMAverage()
    {
        return (launcher.getLauncherActualRPMAverage());
    }

    public double updateLauncher()
    {
        return (launcher.updateLauncher());
    }

    public double getBallVelocity()
    {
        // in inches
        return(launcher.getBallVelocity());
    }

    public void setLights(Lights.LightColors lightColor)
    {
        lights.setLight(lightColor);
    }

    public double adjustAngleForDriverPosition(double angle, RobotStartPosition robotStartPosition)
    {
        switch (robotStartPosition)
        {
            case STRAIGHT:
                angle = angle + PI/2;
                if(angle > (PI))
                    angle = angle - (PI*2);
                break;
            case LEFT:
                angle = angle - PI/2;
                if(angle < (-PI))
                    angle = angle + (PI*2);
                break;
            case RIGHT:
                angle = angle + PI/2;
                if(angle > (PI))
                    angle = angle - (PI*2);
                break;
        }
        return angle;
    }

    private static final String BASE_FOLDER_NAME = "Team14631";
    private static final String TEAM_LOG = "Team14631";


}

