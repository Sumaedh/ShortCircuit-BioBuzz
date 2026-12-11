package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Pitch {

    Servo pitchServo;

    //TODO: FIND THIS
    public double POS_DOWN = 0.175;

    public void initPitch(HardwareMap hwMap) {
        pitchServo = hwMap.get(Servo.class, "pitchServo");
        pitchForShoot();
    }

    public void pitchUp() {
        pitchServo.setPosition(0.15);
    }

    public void pitchForShoot() {
        pitchServo.setPosition(POS_DOWN);
    }
}