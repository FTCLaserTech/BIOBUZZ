package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;

public class Lights
{
    GoBildaPrismDriver prism;
    private PrismAnimations prismAnimations;
    PrismAnimations.Solid prismRed = new PrismAnimations.Solid(Color.RED);
    PrismAnimations.Solid prismOrange = new PrismAnimations.Solid(Color.ORANGE);
    PrismAnimations.Solid prismYellow = new PrismAnimations.Solid(Color.YELLOW);
    PrismAnimations.Solid prismGreen = new PrismAnimations.Solid(Color.GREEN);
    PrismAnimations.Solid prismBlue = new PrismAnimations.Solid(Color.BLUE);
    PrismAnimations.Solid prismPurple = new PrismAnimations.Solid(Color.PURPLE);

    public Lights (HardwareMap hardwareMap)
    {
        prism = hardwareMap.get(GoBildaPrismDriver.class,"prism");
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, prismBlue);

    }
    public enum LightColors {RED, ORANGE, YELLOW, GREEN, BLUE, PURPLE};

    public void setLight(LightColors lightColor)
    {
        switch (lightColor)
        {
            case RED:
                prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, prismRed);
                break;
            case ORANGE:
                prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, prismOrange);
                break;
            case YELLOW:
                prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, prismYellow);
                break;
            case GREEN:
                prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, prismGreen);
                break;
            case BLUE:
                prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, prismBlue);
                break;
            case PURPLE:
                prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, prismPurple);
                break;
        }

    }

}