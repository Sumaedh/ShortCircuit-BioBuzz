package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;
import com.arcrobotics.ftclib.controller.PIDController;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.bylazar.configurables.annotations.Configurable;


@Configurable
@TeleOp
public class OdometryTest extends OpMode {
    private Follower follower;
    private PIDController controller;

    private static double kP = 0.0;
    private static double kI = 0.0;
    private static double kD = 0.0;
    private static double kS = 0.0;
    private double tolerance = Math.toRadians(1);

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(84, 135, Math.toRadians(270)));
        controller = new PIDController(kP, kI, kD);
    }

    @Override
    public void loop() {
        Pose pose = follower.pose();
        double turn = gamepad1.right_stick_x;

        if (gamepad1.right_trigger > 0.75) {
            double targetX = 84;
            double targetY = 74;
            if (pose.y() > 72) {
                targetY = 74;
            } else {
                targetY = 66;
            }
            double targetHeading = Math.atan2(targetY - pose.y(), targetX - pose.x());
            double error = AngleUnit.normalizeRadians(targetHeading - pose.heading());
            controller.setPID(kP, kI, kD);
            if (Math.abs(error) < tolerance) {
                turn = 0;
            } else {
                turn = Range.clip(controller.calculate(0, error) + kS * Math.signum(error), -0.7, 0.7);
            }
            telemetry.addData("Error deg", Math.toDegrees(error));
        } else {
            controller.reset();
        }

        ManualDrive.driveOrHold(
                follower,
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                turn
        );

        follower.update();

        telemetry.addData("X", pose.x());
        telemetry.addData("Y", pose.y());
        telemetry.addData("Heading deg", Math.toDegrees(pose.heading()));
        telemetry.update();
    }
}
