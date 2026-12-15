package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;
import org.firstinspires.ftc.teamcode.robot.Ballstop;
import org.firstinspires.ftc.teamcode.robot.FlowerFlipper;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Launcher;
import org.firstinspires.ftc.teamcode.robot.Turret;

//import dev.nextftc.control.feedforward.SimpleFeedforward;
//import dev.nextftc.control.feedback.PIDController;

@Configurable
public class Robot
{
    //public HardwareMap hm = null;

    public enum RobotStartPosition {STRAIGHT, LEFT, RIGHT};
    public enum TeamColor{RED,BLUE};
    public static TeamColor teamColor = TeamColor.BLUE;

    public static final double PI = 3.14159265;

    private static Launcher launcher;
    private static Intake intake;
    private static Ballstop ballStop;
    private static FlowerFlipper flowerFlipper;
    private static Turret turret;
    public DigitalChannel beamBreak1a;
    public DigitalChannel beamBreak1b;
    public DigitalChannel beamBreak2a;
    public DigitalChannel beamBreak2b;
    public DigitalChannel beamBreak3a;
    public DigitalChannel beamBreak3b;
    public Lights lights = null;

    private GoBildaPrismDriver prism;
    private PrismAnimations.Solid allianceSolid;

    //public SimpleFeedforward launcherController = new SimpleFeedforward(0.00042, 0.0, 0.0);

    public Robot(HardwareMap hardwareMap)
    {
        //hm = hardwareMap;

        launcher = new Launcher(hardwareMap);
        intake = new Intake(hardwareMap);
        ballStop = new Ballstop(hardwareMap);
        flowerFlipper = new FlowerFlipper(hardwareMap);
        turret = new Turret(hardwareMap);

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
        ballStop.setBallStop(Ballstop.BallStopStates.STOPBALLS);
        intake.setIntake(Intake.IntakeStates.FORWARD);
    }
    public void ballsOuttake()
    {
        ballStop.setBallStop(Ballstop.BallStopStates.STOPBALLS);
        intake.setIntake(Intake.IntakeStates.REVERSE);
    }

    public void ballsShoot()
    {
        intake.setIntake(Intake.IntakeStates.FORWARD_SLOW);
        ballStop.setBallStop(Ballstop.BallStopStates.RELEASEBALLS);
    }
    public void ballsStop()
    {
        ballStop.setBallStop(Ballstop.BallStopStates.STOPBALLS);
        intake.setIntake(Intake.IntakeStates.OFF);
    }

    public void flowerUP()
    {
        flowerFlipper.setFlowerFlipper(FlowerFlipper.FlowerFlipperStates.UP);
        intake.setIntake(Intake.IntakeStates.FORWARD);
    }

    public void flowerDown()
    {
        flowerFlipper.setFlowerFlipper(FlowerFlipper.FlowerFlipperStates.DOWN);
        intake.setIntake(Intake.IntakeStates.REVERSE);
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


    boolean runLauncherBoolean = false;

    public class Lights
    {
        private Servo light1;
        private Servo light2;
        private boolean flashing = false;
        private final long flashPeriod = 250;

        public static final double Light_Green = 0.500;
        public static final double Light_Red = 0.280;
        public static final double Light_Blue = 0.611;
        public static final double Light_Purple = 0.666;
        public static final double Light_Yellow = 0.388;
        public static final double Light_Off = 0.000;
        public double lastLightColor = Light_Off;


        public Lights(HardwareMap hm)
        {
            this.light1 = hm.get(Servo.class, "light1");
            this.light2 = hm.get(Servo.class, "light2");
            setLightColor(lastLightColor);
        }
        public void setLightColor(double lightColor)
        {
            if(lightColor != lastLightColor)
            {
                light1.setPosition(lightColor);
                light2.setPosition(lightColor);
                lastLightColor = lightColor;
            }
        }
    }

}

