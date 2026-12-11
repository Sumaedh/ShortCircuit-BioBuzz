package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.controller.PIDController;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "TeleopMeet2 BLUE")
public class TeleopMeet2Blue extends OpMode {
    //Drivetrain dt = new Drivetrain();
    IntakeTransferArm ita = new IntakeTransferArm();
    Shooter shooter = new Shooter();
    Pitch pitch = new Pitch();

    Lights lights = new Lights();

    // wfhurfrufhuxfx9hf389

    private Follower follower;

    private PIDController controller;

    private static double kP = 0.4;
    private static double kI = 0.0;
    private static double kD = 0.01;
    private static double kS = 0.1;
    private double tolerance = Math.toRadians(1);

    @Override
    public void init() {
        //dt.initDrivetrain(hardwareMap);
        ita.initIntakeTransfer(hardwareMap);
        shooter.initShooter(hardwareMap);
        pitch.initPitch(hardwareMap);
        lights.initLights(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(OpModeStorageBlue.autonomousEndPose);
        controller = new PIDController(kP, kI, kD);
    }

    @Override
    public void start() {
        ita.stopShoot();
    }

    @Override
    public void loop() {

        //DRIVETRAIN

        Pose pose = follower.pose();
        double turn = -gamepad1.right_stick_x;

        if (gamepad1.right_trigger > 0.75) {
            double targetX = 84;
            double targetY = 86;
            if (pose.y() > 72) {
                targetY = 86;
            } else {
                targetY = 50;
            }
            double targetHeading = Math.atan2(targetY - pose.y(), targetX - pose.x());
            double error = AngleUnit.normalizeRadians(targetHeading - pose.heading());
            controller.setPID(kP, kI, kD);
            if (Math.abs(error) < tolerance) {
                turn = 0;
            } else {
                turn = Range.clip(controller.calculate(-error, 0.0) + kS * Math.signum(error), -0.7, 0.7);            }
            telemetry.addData("Error deg", Math.toDegrees(error));
        } else {
            controller.setPID(0,0,0);
        }

        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                turn
        );
        follower.update();

        telemetry.addData("X", pose.x());
        telemetry.addData("Y", pose.y());
        telemetry.addData("Heading deg", Math.toDegrees(pose.heading()));
        telemetry.update();


        /*
        if (gamepad1.left_trigger > 0.75) {
            dt.driveMecanumSlower(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        } else {
            dt.driveMecanum(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        }

         */



        pitch.pitchForShoot();


        //SHOOTER - GAMEPAD 1 RIGHT TRIGGER
        if (gamepad2.right_trigger > 0.75) {
            shooter.setCurTargetVelocity("on");
        } else {
            shooter.setCurTargetVelocity("off");
        }

        shooter.PIDFShootingLoop();


        // LIGHTS
        /*
        if (shooter.shooterAtTarget() && shooter.curTargetVelocity != 0) {
            lights.ready();
        } else {
            lights.notReady();
        }

         */


        // INTAKE
        if (gamepad1.aWasPressed()) {
            ita.intakeOn();
            ita.stopShoot();
        } else if (gamepad1.bWasPressed()) {
            ita.intakeOff();
            ita.stopShoot();
        } else if (gamepad1.yWasPressed()) {
            ita.intakeReverse();
        } else if (gamepad2.dpadUpWasPressed()) {
            ita.transferShoot();
            ita.continueShoot();
        }


        // ARM
        if (gamepad1.dpadUpWasPressed()) {
            ita.armUp();
        } else if (gamepad1.dpadDownWasPressed()) {
            ita.intakeFlower();
        }

        telemetry.addData("target velocity: ", shooter.curTargetVelocity);
        telemetry.addData("error (left): ", shooter.curTargetVelocity - shooter.leftShootingMotor.getVelocity());
        telemetry.addData("error (right): ", shooter.curTargetVelocity - shooter.rightShootingMotor.getVelocity());


        // LIGHTS — distance from shooting target
        Pose currentPose = follower.pose();

        double targetXlight = 84;
        double targetYlight;

        if (currentPose.y() > 72) {
            targetYlight = 79;
        } else {
            targetYlight = 55;
        }

        double xDifference = Math.abs(targetXlight - currentPose.x());
        double yDifference = Math.abs(targetYlight - currentPose.y());

        double distance = Math.sqrt(
                xDifference * xDifference + yDifference * yDifference
        );

        if (distance >= 55 && distance <= 59) {
            lights.ready();
        } else {
            lights.notReady();
        }

        telemetry.addData("Target distance (in)", distance);
        telemetry.update();
    }
}