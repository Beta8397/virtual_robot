package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

@Autonomous
public class TestBlinkin extends OpMode {

    RevBlinkinLedDriver blinkin;
    RevBlinkinLedDriver.BlinkinPattern pattern = RevBlinkinLedDriver.BlinkinPattern.values()[0];

    public void init(){
        blinkin = hardwareMap.get(RevBlinkinLedDriver.class, "blinkin");
    }

    public void start(){
        blinkin.setPattern(pattern);
    }

    public void loop(){
        if (gamepad1.aWasPressed()){
            pattern = pattern.next();
            blinkin.setPattern(pattern);
        }

        if (gamepad1.bWasPressed()){
            pattern = pattern.previous();
            blinkin.setPattern(pattern);
        }

        telemetry.addData("Pattern", pattern);
        telemetry.addData("A for next pattern, B for previous", "");
    }
}
