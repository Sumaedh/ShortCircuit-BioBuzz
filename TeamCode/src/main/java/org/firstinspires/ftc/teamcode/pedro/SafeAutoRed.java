package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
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
public class SafeAutoRed extends OpMode {
    private Follower follower;

    IntakeTransferArm ita = new IntakeTransferArm();
    Shooter shooter = new Shooter();
    Pitch pitch = new Pitch();
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(82.7918, 6.0483, 90);
    private final Pose path1 = poseFactory.of(131.7624, 25.3542, 180);
    private final Pose path1Control1 = poseFactory.of(95.6761, 34.6629, 0);

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Command autoRoutine() {
        return sequential(
                pitchPosition,
                pause(5000),
                armUp,
                activateShooter,
                waitForShooter,
                continueShoot,
                pause(500),
                transferToShoot,
                pause(1000),
                dectivateShooter,
                stopShoot,
                follow(follower, path1())
        );
    }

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
