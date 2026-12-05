package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "LeaveClosePower")
public class LeaveClosePower extends OpMode {

    private static final double START_DELAY_MS = 500;

    private static final double DISTANCE_IN = 58;

    private static final double DRIVE_POWER = 0.4;

    private static final double INCHES_PER_SEC = 30;

    private static final double DRIVE_MS = DISTANCE_IN / INCHES_PER_SEC * 1000;

    private static final String FRONT_LEFT_NAME  = "frontLeft";
    private static final String FRONT_RIGHT_NAME = "frontRight";
    private static final String BACK_LEFT_NAME   = "backLeft";
    private static final String BACK_RIGHT_NAME  = "backRight";

    private enum State { WAIT, DRIVE, DONE }

    private final ElapsedTime timer = new ElapsedTime();

    private DcMotor frontLeft, frontRight, backLeft, backRight;

    private State state = State.WAIT;

    @Override
    public void init() {
        frontLeft  = hardwareMap.get(DcMotor.class, FRONT_LEFT_NAME);
        frontRight = hardwareMap.get(DcMotor.class, FRONT_RIGHT_NAME);
        backLeft   = hardwareMap.get(DcMotor.class, BACK_LEFT_NAME);
        backRight  = hardwareMap.get(DcMotor.class, BACK_RIGHT_NAME);

        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor m : driveMotors()) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    @Override
    public void start() {
        timer.reset();
        state = State.WAIT;
    }

    @Override
    public void loop() {
        switch (state) {
            case WAIT:
                if (timer.milliseconds() >= START_DELAY_MS) {
                    setDrivePower(DRIVE_POWER);
                    timer.reset();
                    state = State.DRIVE;
                }
                break;




            case DRIVE:
                if (timer.milliseconds() >= DRIVE_MS) {
                    setDrivePower(0);
                    state = State.DONE;
                }
                break;

            case DONE:
                break;
        }

        telemetry.addData("State", state);
        telemetry.addData("Drive time (ms)", "%.0f", DRIVE_MS);
        telemetry.update();
    }

    @Override
    public void stop() {
        setDrivePower(0);
    }

    private DcMotor[] driveMotors() {
        return new DcMotor[] { frontLeft, frontRight, backLeft, backRight };
    }

    private void setDrivePower(double power) {
        if (frontLeft == null) {
            return;
        }
        for (DcMotor m : driveMotors()) {
            m.setPower(power);
        }
    }
}