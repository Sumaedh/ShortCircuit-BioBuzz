package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.IntakeTransferArm;
import org.firstinspires.ftc.teamcode.OpModeStorageBlue;
import org.firstinspires.ftc.teamcode.OpModeStorageRed;
import org.firstinspires.ftc.teamcode.Pitch;
import org.firstinspires.ftc.teamcode.Shooter;

@Autonomous
public class ShootingAutoRed extends OpMode {

    private Follower follower;

    IntakeTransferArm ita = new IntakeTransferArm();
    Shooter shooter = new Shooter();
    Pitch pitch = new Pitch();

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(83.9226, 135.5326, 270);
    private final Pose tosideflower = poseFactory.of(118, 95.5, 0);
    private final Pose tosideflowerControl1 = poseFactory.of(96.3523, 114.3031, 0);
    private final Pose tosideflowerControl2 = poseFactory.of(112.0077, 105.0458, 0);
    private final Pose sideflowerintakeStart = poseFactory.of(116, 95.5, 0);
    private final Pose sideflowerintake = poseFactory.of(128.35, 95.3226, 0);
    private final Pose sideflowertofarshotStart = poseFactory.of(128.35, 95.3226, 0);
    private final Pose sideflowertofarshot = poseFactory.of(81.8274, 6.2543, 87);
    private final Pose sideflowertofarshotControl1 = poseFactory.of(116.9398, 37.7229, 0);
    private final Pose sideflowertofarshotControl2 = poseFactory.of(80.2042, 16.3604, 0);
    private final Pose tofarflowerStart = poseFactory.of(81.8274, 6.2543, 87);
    private final Pose tofarflower = poseFactory.of(93, 27.5, 270);
    private final Pose tofarflowerControl1 = poseFactory.of(84.8139, 14.7719, 0);
    private final Pose tofarflowerControl2 = poseFactory.of(88.1868, 24.6206, 0);
    private final Pose farflowerintakeStart = poseFactory.of(93, 27.5, 270);
    private final Pose farflowerintake = poseFactory.of(93, 13.0709, 270);
    private final Pose backoutoffarflowerStart = poseFactory.of(93, 12.0709, 270);
    private final Pose backoutoffarflower = poseFactory.of(93, 27.5, 270);
    private final Pose backtofarshotStart = poseFactory.of(93, 27.5, 270);
    private final Pose backtofarshot = poseFactory.of(82.0049, 6, 90);
    private final Pose backtofarshotControl1 = poseFactory.of(89.2536, 23.2812, 0);
    private final Pose backtofarshotControl2 = poseFactory.of(91.7472, 16.6943, 0);
    private final Pose toloadingzoneStart = poseFactory.of(82.0049, 6.964, 90);
    private final Pose toloadingzone = poseFactory.of(124, 28.4122, 0);
    private final Pose toloadingzoneControl1 = poseFactory.of(81.8739, 20.7263, 0);
    private final Pose toloadingzoneControl2 = poseFactory.of(119.4637, 29.4116, 0);

    public Path tosideflower() {
        return Paths.curve(start, tosideflowerControl1, tosideflowerControl2, tosideflower).linear(start, tosideflower);
    }

    public Path sideflowerintake() {
        return Paths.line(sideflowerintakeStart, sideflowerintake).linear(sideflowerintakeStart, sideflowerintake);
    }

    public Path sideflowerintakecomeout() {
        return Paths.line(sideflowerintake, sideflowerintakeStart).linear(sideflowerintake, sideflowerintakeStart);
    }

    public Path sideflowerintakecomebackin() {
        return Paths.line(sideflowerintakeStart,sideflowerintake).linear(sideflowerintakeStart, sideflowerintake);
    }

    public Path sideflowertofarshot() {
        return Paths.curve(sideflowertofarshotStart, sideflowertofarshotControl1, sideflowertofarshotControl2, sideflowertofarshot).linear(sideflowertofarshotStart, sideflowertofarshot);
    }

    public Path tofarflower() {
        return Paths.curve(tofarflowerStart, tofarflowerControl1, tofarflowerControl2, tofarflower).linear(tofarflowerStart, tofarflower);
    }

    public Path farflowerintake() {
        return Paths.line(farflowerintakeStart, farflowerintake).linear(farflowerintakeStart, farflowerintake);
    }

    public Path backoutoffarflower() {
        return Paths.line(backoutoffarflowerStart, backoutoffarflower).linear(backoutoffarflowerStart, backoutoffarflower);
    }

    public Path gobackintofarflower() {
        return Paths.line(backoutoffarflower, farflowerintake).linear(backoutoffarflower, farflowerintake);
    }

    public Path backtofarshot() {
        return Paths.curve(backtofarshotStart, backtofarshotControl1, backtofarshotControl2, backtofarshot).linear(backtofarshotStart, backtofarshot);
    }

    public Path toloadingzone() {
        return Paths.curve(toloadingzoneStart, toloadingzoneControl1, toloadingzoneControl2, toloadingzone).linear(toloadingzoneStart, toloadingzone);
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                // 1st shot
                pitchPosition,
                activateShooter,
                waitForShooter,
                continueShoot,
                pause(500),
                transferToShoot,
                pause(1000),
                dectivateShooter,
                stopShoot,
                followAndPrepArmForFlower(tosideflower()),
                intakeOn,
                //follow(follower, sideflowerintake()),
                race(
                        waitMs(2200),
                        follow(follower, sideflowerintake())
                ),
                pause(700),
                follow(follower, sideflowerintakecomeout()),
                //follow(follower, sideflowerintakecomebackin()),
                race(
                        waitMs(2200),
                        follow(follower, sideflowerintakecomebackin())
                ),
                pause(700),
                followAndPrepArmForShooting(sideflowertofarshot()),

                // 2nd shot
                waitForShooter,
                continueShoot,
                pause(500),
                transferToShoot,
                pause(1000),
                dectivateShooter,
                stopShoot,
                followAndPrepArmForFlower(tofarflower()),
                //follow(follower, farflowerintake()),
                race(
                        waitMs(2200),
                        follow(follower, farflowerintake())
                ),
                pause(700),
                follow(follower, backoutoffarflower()),
                //follow(follower, gobackintofarflower()),
                race(
                        waitMs(2200),
                        follow(follower, gobackintofarflower())
                ),
                pause(700),
                follow(follower, backoutoffarflower()),
                followAndPrepArmForShooting(backtofarshot()),

                // 3rd shot
                waitForShooter,
                continueShoot,
                pause(500),
                transferToShoot,
                pause(1000),
                dectivateShooter,
                stopShoot,
                stopIntake,
                armUp,
                follow(follower, toloadingzone())
        );
    }

    public Command followAndPrepArmForShooting(Path path) {
        return parallel(
                follow(follower, path),
                sequential(
                        waitMs(700),
                        instant(() -> shooter.setCurTargetVelocity("on")),
                        instant(() -> ita.armUp())
                )
        );
    }

    public Command followAndPrepArmForFlower(Path path) {
        return parallel(
                follow(follower, path),
                sequential(
                        instant(() -> shooter.setCurTargetVelocity("off")),
                        waitMs(350), // 12 inches from end
                        instant(() -> ita.intakeFlower())
                )
        );
    }

    // GENERAL
    public Command pause(int time) {
        return sequential(
                waitMs(time)
        );
    }

    Command pitchPosition =
            instant(() -> pitch.pitchForShoot());
    Command continueShoot =
            instant(() -> ita.continueShoot());

    Command stopShoot =
            instant(() -> ita.stopShoot());

    // SHOOTER
    Command activateShooter =
            instant(() -> shooter.setCurTargetVelocity("on"));
    Command dectivateShooter =
            instant(() -> shooter.setCurTargetVelocity("off"));
    Command waitForShooter =
            waitUntil(() -> shooter.shooterAtTarget());


    // TRANSFER
    Command transferToShoot = instant(() -> ita.transferShoot());
    Command stopIntake = instant(() -> ita.stopShoot());
    Command intakeOn = instant(() -> ita.intakeOn());

    // ARM
    Command armUp = instant(() -> ita.armUp());
    Command armDown = instant(() -> ita.intakeFlower());

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        ita.initIntakeTransfer(hardwareMap);
        shooter.initShooter(hardwareMap);
        pitch.initPitch(hardwareMap);
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        shooter.PIDFShootingLoop();
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }

    @Override
    public void stop() {
        Pose endPose = follower.pose();

        OpModeStorageRed.autonomousEndPose = PoseFactory.radians()
                .mirrorX(70.5)
                .mirrorY(70.5)
                .of(endPose.x(), endPose.y(), endPose.heading());
    }
}
