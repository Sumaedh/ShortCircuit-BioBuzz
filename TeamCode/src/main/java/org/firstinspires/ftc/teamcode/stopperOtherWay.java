package org.firstinspires.ftc.teamcode;


import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@Configurable
@TeleOp
public class stopperOtherWay extends OpMode {

    Servo shotStopper;
    public static double pos = 0;


    @Override
    public void init() {
        shotStopper = hardwareMap.get(Servo.class,"shotStopper");
        shotStopper.setDirection(Servo.Direction.REVERSE);
    }

    @Override
    public void loop() {

        shotStopper.setPosition(pos);
    }
}
