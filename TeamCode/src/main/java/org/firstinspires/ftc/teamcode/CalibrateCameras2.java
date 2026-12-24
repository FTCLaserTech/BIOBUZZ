/* Copyright (c) 2023 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.helpers.Storage;

/*
 * This OpMode illustrates the basics of AprilTag recognition and pose estimation, using
 * two webcams.
 *
 * Use Android Studio to Copy this Class, and Paste it into your team's code folder with a new name.
 * Remove or comment out the @Disabled line to add this OpMode to the Driver Station OpMode list.
 */
@TeleOp(name = "Calibrate Cameras2", group = "Calibrate")
//@Disabled
public class CalibrateCameras2 extends OpMode
{
   private CameraFunctions cameraFunctions;
    private Robot.TeamColor teamColor = Robot.TeamColor.RED;

    private int exposure = 1;
    private int minExposure = 1;
    private int maxExposure = 250;
    private int gain = 1;
    private int minGain = 1;
    private int maxGain = 100;

    ElapsedTime runtime = new ElapsedTime();
    double lastTime = 0.0;

    @Override
    public void init()
    {
        Storage.opMode = this;

        cameraFunctions = new CameraFunctions(hardwareMap);
        cameraFunctions.stopStreaming();
        exposure = cameraFunctions.getExposure();
        gain = cameraFunctions.getGain();
    }

    @Override
    public void init_loop()
    {
        ;
    }

    @Override
    public void start()
    {
        cameraFunctions.resumeStreaming();
        runtime.reset();
    }

    @Override
    public void loop()
    {
        double currentTime = runtime.time();
        telemetry.addData("Loop Time (ms): ", (currentTime-lastTime)*1000.0);
        lastTime = currentTime;

        telemetry.addData("A to change teamColor: ", teamColor);
        if(gamepad1.aWasPressed())
        {
            if(teamColor == Robot.TeamColor.BLUE)
                teamColor = Robot.TeamColor.RED;
            else
                teamColor = Robot.TeamColor.BLUE;
        }

        // Save CPU resources; can resume streaming when needed.
        telemetry.addLine("DpadDown to stop streaming");
        telemetry.addLine("DpadUp to start streaming");
        if (gamepad1.dpad_down)
        {
            cameraFunctions.stopStreaming();
        }
        else if (gamepad1.dpad_up)
        {
            cameraFunctions.resumeStreaming();
        }

        telemetry.addLine("Exposure: left bump/trig | Gain: right bump/trig");
        telemetry.addData("Exposure", "%d  (%d - %d) | Gain1 %d  (%d - %d)", exposure, minExposure, maxExposure, gain, minGain, maxGain);

        // look for clicks to change exposure
        if (gamepad1.leftBumperWasPressed())
        {
            exposure = Range.clip(exposure + 1, minExposure, maxExposure);
            cameraFunctions.setManualExposure(exposure, gain);
        }
        else if (gamepad1.leftTriggerWasPressed())
        {
            exposure = Range.clip(exposure - 1, minExposure, maxExposure);
            cameraFunctions.setManualExposure(exposure, gain);
        }

        // look for clicks to change the gain
        if (gamepad1.rightBumperWasPressed())
        {
            gain = Range.clip(gain + 1, minGain, maxGain);
            cameraFunctions.setManualExposure(exposure, gain);
        }
        else if (gamepad1.rightTriggerWasPressed())
        {
            gain = Range.clip(gain - 1, minGain, maxGain);
            cameraFunctions.setManualExposure(exposure, gain);
        }

        CameraFunctions.HivePosition hivePosition = cameraFunctions.checkHivePosition(teamColor);
        telemetry.addData("Hive Position: ", hivePosition);

        // Push telemetry to the Driver Station.
        telemetry.update();

    }   // end loop

    @Override
    public void stop()
    {
        cameraFunctions.closeCamera();
    }

}   // end class
