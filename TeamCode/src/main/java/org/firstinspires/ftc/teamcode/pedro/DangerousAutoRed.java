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
import org.firstinspires.ftc.teamcode.OpModeStorageRed;
import org.firstinspires.ftc.teamcode.Pitch;
import org.firstinspires.ftc.teamcode.Shooter;

@Autonomous
public class DangerousAutoRed extends OpMode {

    private Follower follower;

    IntakeTransferArm ita = new IntakeTransferArm();
    Shooter shooter = new Shooter();
    Pitch pitch = new Pitch();

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(83.9226, 135.5326, 270);
    private final Pose tosideGarden = poseFactory.of(134, 131, 90);
    private final Pose tosideGardenControl1 = poseFactory.of(120, 92.43, 90);
    //private final Pose tosideGardenControl2 = poseFactory.of(99.5876, 126.6922, 0);
    private final Pose intakeGardenStart = poseFactory.of(133, 129, 90);
    private final Pose intakeGarden = poseFactory.of(133, 132, 83);
    private final Pose gardentoFarShotStart = poseFactory.of(133, 132, 83);
    private final Pose gardentoFarShot = poseFactory.of(82.0049, 6, 90);
    private final Pose gardentoFarShotControl1 = poseFactory.of(122, 37.7229, 0);
    private final Pose gardentoFarShotControl2 = poseFactory.of(80.2042, 33, 0);
    private final Pose tofarflowerStart = poseFactory.of(81.8274, 6.2543, 87);
    private final Pose tofarflower = poseFactory.of(93, 27.5, 270);
    private final Pose tofarflowerControl1 = poseFactory.of(84.8139, 14.7719, 0);
    private final Pose tofarflowerControl2 = poseFactory.of(88.1868, 24.6206, 0);
    private final Pose farflowerintakeStart = poseFactory.of(93, 27.5, 270);
    private final Pose farflowerintake = poseFactory.of(93, 12.5, 270);
    private final Pose backoutoffarflowerStart = poseFactory.of(93, 12.5, 270);
    private final Pose backoutoffarflower = poseFactory.of(93, 27.5, 270);
    private final Pose backtofarshotStart = poseFactory.of(93, 27.5, 270);
    private final Pose backtofarshot = poseFactory.of(82.0049, 6, 90);
    private final Pose backtofarshotControl1 = poseFactory.of(89.2536, 23.2812, 0);
    private final Pose backtofarshotControl2 = poseFactory.of(91.7472, 16.6943, 0);
    private final Pose farshottosideflowerStart = poseFactory.of(82.0049, 6, 90);
    private final Pose farshottosideflower = poseFactory.of(127.35, 95.3226, 0);
    private final Pose farshottosideflowerControl1 = poseFactory.of(86, 41, 0);
    private final Pose farshottosideflowerControl2 = poseFactory.of(130, 60, 0);
    private final Pose farshottosideflowerControl3 = poseFactory.of(94, 100, 0);
    private final Pose sideflowerintakeStart = poseFactory.of(116, 95.5, 0);
    private final Pose sideflowerintake = poseFactory.of(128.35, 95.3226, 0);
    private final Pose sideflowercomeoutStart = poseFactory.of(128.35, 95.3226, 0);
    private final Pose sideflowercomeout = poseFactory.of(122.35, 95.3226, 360);
    private final Pose backtostartStart = poseFactory.of(122.5649, 95.3226, 360);
    private final Pose backtostart = poseFactory.of(80.7289, 6.3639, 90);
    private final Pose backtostartControl1 = poseFactory.of(114.7629, 54.2322, 0);
    private final Pose fullparkStart = poseFactory.of(80.7289, 6.3639, 90);
    private final Pose fullpark = poseFactory.of(133.2419, 24.7455, 180);
    private final Pose fullparkControl1 = poseFactory.of(111.4187, 24.1791, 0);

    public Path tosideGarden() {
        return Paths.curve(start, tosideGardenControl1, tosideGarden).linear(start, tosideGarden);
    }

    public Path intakeGarden() {
        return Paths.line(intakeGardenStart, intakeGarden).linear(intakeGardenStart, intakeGarden);
    }

    public Path gardentoFarShot() {
        return Paths.curve(gardentoFarShotStart, gardentoFarShotControl1, gardentoFarShotControl2, gardentoFarShot).linear(gardentoFarShotStart, gardentoFarShot);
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

    public Path farshottosideflower() {
        return Paths.curve(farshottosideflowerStart, farshottosideflowerControl1, farshottosideflowerControl2, farshottosideflowerControl3, farshottosideflower).linear(farshottosideflowerStart, farshottosideflower);
    }

    public Path sideflowerintakecomeout() {
        return Paths.line(sideflowerintake, sideflowerintakeStart).linear(sideflowerintake, sideflowerintakeStart);
    }

    public Path sideflowerintakecomebackin() {
        return Paths.line(sideflowerintakeStart,sideflowerintake).linear(sideflowerintakeStart, sideflowerintake);
    }

    public Path sideflowercomeout() {
        return Paths.line(sideflowercomeoutStart, sideflowercomeout).linear(sideflowercomeoutStart, sideflowercomeout);
    }

    public Path backtostart() {
        return Paths.curve(backtostartStart, backtostartControl1, backtostart).linear(backtostartStart, backtostart);
    }

    public Path fullpark() {
        return Paths.curve(fullparkStart, fullparkControl1, fullpark).linear(fullparkStart, fullpark);
    }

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
                follow(follower, tosideGarden()),
                intakeOn,
                //follow(follower, intakeGarden()),
                race(
                        waitMs(2200),
                        follow(follower, intakeGarden())
                ),
                pause(800),
                stopIntake,
                followAndPrepArmForShooting(gardentoFarShot()),
                waitForShooter,
                continueShoot,
                pause(500),
                transferToShoot,
                pause(1000),
                dectivateShooter,
                stopShoot,
                followAndPrepArmForFlower(tofarflower(), 500),
                //follow(follower, farflowerintake()),
                race(
                        waitMs(2200),
                        follow(follower, farflowerintake())
                ),
                pause(700),
                //follow(follower, backoutoffarflower()),
                //follow(follower, gobackintofarflower()),
                //pause(700),
                follow(follower, backoutoffarflower()),
                followAndPrepArmForShooting(backtofarshot()),
                waitForShooter,
                continueShoot,
                pause(500),
                transferToShoot,
                pause(1000),
                dectivateShooter,
                stopShoot,
                armUp,
                intakeOn,
                followAndPrepArmForFlower(farshottosideflower(), 700),
                pause(700),
                //follow(follower, sideflowerintakecomeout()),
                //follow(follower, sideflowerintakecomebackin()),
                //pause(700),
                follow(follower,sideflowercomeout()),
                followAndPrepArmForShooting(backtostart()),
                waitForShooter,
                continueShoot,
                pause(500),
                transferToShoot,
                pause(1000),
                dectivateShooter,
                stopShoot,
                stopIntake,
                follow(follower,fullpark())
        );
    }
    Command pitchPosition =
            instant(() -> pitch.pitchForShoot());

    public Command followAndPrepArmForShooting(Path path) {
        return parallel(
                follow(follower, path),
                sequential(
                        waitMs(500),
                        instant(() -> shooter.setCurTargetVelocity("on")),
                        instant(() -> ita.armUp())
                )
        );
    }

    public Command followAndPrepArmForFlower(Path path, int time) {
        return parallel(
                follow(follower, path),
                sequential(
                        instant(() -> shooter.setCurTargetVelocity("off")),
                        waitMs(time), // 12 inches from end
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
