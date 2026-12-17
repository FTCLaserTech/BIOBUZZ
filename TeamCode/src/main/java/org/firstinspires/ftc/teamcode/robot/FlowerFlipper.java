package org.firstinspires.ftc.teamcode.robot;

//import static org.firstinspires.ftc.teamcode.robot.FlowerFlipper.flowerFlipperStates.DOWN;
//import static org.firstinspires.ftc.teamcode.robot.FlowerFlipper.flowerFlipperStates.NA;
//import static org.firstinspires.ftc.teamcode.robot.FlowerFlipper.flowerFlipperStates.UP;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class FlowerFlipper
{
    private Servo flowerFlipper1;
    private Servo flowerFlipper2;

    public FlowerFlipper(HardwareMap hardwareMap)
    {
        flowerFlipper1 = hardwareMap.get(Servo.class, "flowerFlipper1");
        flowerFlipper2 = hardwareMap.get(Servo.class, "flowerFlipper2");

    }

    public enum FlowerFlipperStates {NA, DOWN, UP};
    FlowerFlipperStates currentflowerFlipperState = FlowerFlipperStates.NA;
    public void setFlowerFlipper(FlowerFlipperStates flowerFlipperState)
    {
        switch (flowerFlipperState)
        {
            case DOWN:
                if(flowerFlipperState != currentflowerFlipperState)
                {
                    flipperDown();
                    currentflowerFlipperState = flowerFlipperState;
                }
                break;
            case UP:
                if(flowerFlipperState != currentflowerFlipperState)
                {
                    flipperUP();
                    currentflowerFlipperState = flowerFlipperState;
                }
                break;
            case NA:
                break;
        }
    }

    private void flipperUP()
    {
        flowerFlipper1.setPosition(0.0);
        flowerFlipper2.setPosition(1.0);
    }

    private void flipperDown()
    {
        flowerFlipper1.setPosition(1.0);
        flowerFlipper2.setPosition(0.0);
    }
}
