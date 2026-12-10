package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;

import org.firstinspires.ftc.teamcode.helpers.Storage;

import java.util.List;

public class Turret
{
    private enum TurretControl {SERVO,MOTOR};
    private TurretControl turretControl = TurretControl.SERVO;

    private DcMotorEx turretMotor;
    private Servo turretServo;
    private TouchSensor turretHomeSensor;
    private HardwareMap hardwareMap;

    private double turretRatio = 2.75;
    private double servoRatio = 3.2;
    private double turretServoRatio = servoRatio/turretRatio;
    private double turretPositionOffsetDegrees = 0.0;
    //private double motorGear = 20.0;
    //private double turretGear = 176.0;

    double turretTicksPerRev = 28.0; // Gobilda 5203 - 6000
    private double turretTargetPositionDegrees = 0.0;
    public Turret(HardwareMap hardwareMap)
    {
        this.hardwareMap = hardwareMap;

        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        turretMotor.setDirection(DcMotorEx.Direction.REVERSE);
        turretMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        turretMotor.setTargetPosition(0);
        turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turretMotor.setVelocity(0.0);

        turretServo = hardwareMap.get(Servo.class,"turretServo");
        turretServo.setDirection(Servo.Direction.FORWARD);

        turretHomeSensor = hardwareMap.get(TouchSensor.class, "turretHomeSensor");
    }

    public void updateTurret()
    {
        switch(turretControl)
        { // servo
            case SERVO:
                break;
            case MOTOR:
                break;
        }
    }
    public void setTurretTargetPositionDegrees(double turretTargetPositionDegrees)
    {
        this.turretTargetPositionDegrees = turretTargetPositionDegrees;
        switch (turretControl)
        { // servo
            case SERVO:
                if ( turretTargetPositionDegrees > 90.0)
                {
                    turretTargetPositionDegrees = 90.0;
                } else if (turretTargetPositionDegrees < -90.0)
                {
                    turretTargetPositionDegrees = -90.0;
                }
                turretServo.setPosition(turretPositionToServoPosition(turretTargetPositionDegrees));
            case MOTOR:
                break;
        }
    }

    public double servoPositionToTurretPosition(double servoPosition)
    {
        double servoRotation = servoPosition * 360.0 - 180.0;
        double turretPosition = servoRotation * turretServoRatio - turretPositionOffsetDegrees;
        return (turretPosition);
    }

    public double turretPositionToServoPosition(double turretPosition)
    {
        double servoRotation = (turretPosition + turretPositionOffsetDegrees) / turretServoRatio;
        double servoPosition = (servoRotation + 180.0) / 360.0;
        Storage.opMode.telemetry.addData("turretPosition: ", turretPosition);
        Storage.opMode.telemetry.addData("servoPosition: ", servoPosition);
        return (servoPosition);
    }

    public double getTurretTargetPositionDegrees()
    {
        return(turretTargetPositionDegrees);
    }

    public void homeTurret()
    {
        //start motor
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setPower(0.14);
        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs)
        {
            hub.clearBulkCache();
        }
        while (!turretHomeSensor.isPressed())
        {
            for (LynxModule hub : allHubs)
            {
                hub.clearBulkCache();
            }
            //localLop.telemetry.addLine("Homing...");
            //localLop.telemetry.addData("turretHomeSensor", turretHomeSensor.isPressed());
            //localLop.telemetry.update();
        }
        //stop
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setPower(0.0);
        //localLop.telemetry.addLine("Homing Complete");
        //localLop.telemetry.update();
        //safeWaitSeconds(5.0);
        //setTurretMode(turretMode);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
}
