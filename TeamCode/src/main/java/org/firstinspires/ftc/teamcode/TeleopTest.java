package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
@Configurable
@TeleOp(name = "BIO-BUZZ TeleOp Testing Hub", group = "BIO-BUZZ")
public class TeleopTest extends OpMode {

    public static double pShooting = 0.0;
    public static double iShooting = 0.0;
    public static double dShooting = 0.0;
    public static double fShooting = 0.0;
    public static double curTargetVelocity = 0.0;

    public static double shooterPower = 0;

    public static double stopperPos = 0;
    public static double intakeMotorPower = 0.0;
    public static double armPos = 0.0;
    public static double pitchPos = 0.0;

    DcMotorEx leftShootingMotor;
    DcMotorEx rightShootingMotor;
    DcMotorEx rightIntakeMotor;
    DcMotorEx leftIntakeMotor;
    Servo arm;
    Servo pitchServo;
    Servo shotStopper;

    // 0.32 for arm



    private void applyShooterPIDF() {
        PIDFCoefficients pidf = new PIDFCoefficients(pShooting, iShooting, dShooting, fShooting);
        leftShootingMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidf);
        rightShootingMotor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pidf);
    }

    @Override
    public void init() {
        leftShootingMotor = hardwareMap.get(DcMotorEx.class, "leftShootingMotor");
        rightShootingMotor = hardwareMap.get(DcMotorEx.class, "rightShootingMotor");

        //leftShootingMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        //leftShootingMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        //leftShootingMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        leftShootingMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        //rightShootingMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        //rightShootingMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        //rightShootingMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        applyShooterPIDF();

        rightIntakeMotor = hardwareMap.get(DcMotorEx.class, "rightIntakeMotor");
        leftIntakeMotor = hardwareMap.get(DcMotorEx.class, "leftIntakeMotor");
        leftIntakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        arm = hardwareMap.get(Servo.class, "arm");
        arm.setDirection(Servo.Direction.REVERSE);

        pitchServo = hardwareMap.get(Servo.class, "pitchServo");

        shotStopper = hardwareMap.get(Servo.class, "shotStopper");

        telemetry.addData("Status", "Testing Hub Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {
        applyShooterPIDF();
        leftShootingMotor.setVelocity(curTargetVelocity);
        rightShootingMotor.setVelocity(curTargetVelocity);

        //leftShootingMotor.setPower(shooterPower);
        //rightShootingMotor.setPower(shooterPower);

        rightIntakeMotor.setPower(intakeMotorPower);
        leftIntakeMotor.setPower(intakeMotorPower);

        arm.setPosition(armPos);
        pitchServo.setPosition(pitchPos);
        shotStopper.setPosition(stopperPos);

        sendTestingTelemetry();
    }



    private void sendTestingTelemetry() {

        telemetry.addData("--- SHOOTER ---", "");
        telemetry.addData("Target Velocity", curTargetVelocity);
        telemetry.addData("Left Velocity", leftShootingMotor.getVelocity());
        telemetry.addData("Right Velocity", rightShootingMotor.getVelocity());
        telemetry.addData("P / I / D / F", pShooting + " / " + iShooting + " / " + dShooting + " / " + fShooting);


        telemetry.addData("shooter power", shooterPower);
        telemetry.addData("--- INTAKE & ARM ---", "");
        telemetry.addData("Intake Power", intakeMotorPower);
        telemetry.addData("Arm Position", armPos);

        telemetry.addData("--- PITCH SERVO ---", "");
        telemetry.addData("Pitch Position", pitchPos);
        telemetry.update();
    }
}