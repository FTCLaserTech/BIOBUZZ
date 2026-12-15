package org.firstinspires.ftc.teamcode.robot;


import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;
import org.firstinspires.ftc.teamcode.Robot;

public class Lights
{
    private Lights lights;


    private GoBildaPrismDriver prism;
    private PrismAnimations.Solid allianceSolid;

    public Lights(HardwareMap hardwareMap) {
        // 1. Grab the Prism driver from the Robot Configuration ("prism")
        prism = hardwareMap.get(GoBildaPrismDriver.class, "prism");

        // 2. Set up the solid color animation at 50% brightness
        allianceSolid = new PrismAnimations.Solid(Color.RED);
        allianceSolid.setBrightness((int) 0.5f);

        // 3. Immediately set the LEDs to match Robot.teamColor on startup
        setAllianceColor(Robot.teamColor);
    }

    // Call this anytime you want to change the alliance color
    public void setAllianceColor(Robot.TeamColor color)
    {
        Robot.teamColor = color;

        if (color == Robot.TeamColor.RED)
        {
            PrismAnimations.Solid;
        } else
        {
            allianceSolid.setPrimaryColor(Color.BLUE);
        }

        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, allianceSolid);
    }
}
