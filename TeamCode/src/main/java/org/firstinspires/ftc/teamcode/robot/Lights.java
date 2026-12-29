package org.firstinspires.ftc.teamcode.robot;


import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;
import org.firstinspires.ftc.teamcode.Robot;

public class Lights
{
    GoBildaPrismDriver prism;
    private PrismAnimations prismAnimations;
    PrismAnimations.Solid prismBlue = new PrismAnimations.Solid(Color.BLUE);
    PrismAnimations.Solid prismRed = new PrismAnimations.Solid(Color.RED);

    public Lights (HardwareMap hardwareMap)
    {
        prism = hardwareMap.get(GoBildaPrismDriver.class,"prism");
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, prismBlue);
    
    }
    public enum LightColors {BLUE, RED};

    public void setLight(LightColors lightColor)
    {
        switch (lightColor)
        {
            case BLUE:
                prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, prismBlue);
                break;
            case RED:
                prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, prismRed);
                break;
        }

    }

}

