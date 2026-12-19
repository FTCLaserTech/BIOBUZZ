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
        flipperUP();
    }

    public enum FlowerFlipperState {NA, DOWN, UP};
    FlowerFlipperState currentflowerFlipperState = FlowerFlipperState.NA;

    public void flipperUP()
    {
        flowerFlipper1.setPosition(0.0);
        flowerFlipper2.setPosition(1.0);
        currentflowerFlipperState = FlowerFlipperState.UP;
    }

    public void flipperDown()
    {
        flowerFlipper1.setPosition(1.0);
        flowerFlipper2.setPosition(0.0);
        currentflowerFlipperState = FlowerFlipperState.DOWN;

    }

    public FlowerFlipperState getCurrentflowerFlipperState()
    {
        return (currentflowerFlipperState);
    }
}
