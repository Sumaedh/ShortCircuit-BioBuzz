package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.Scheduler.schedule;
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


public class RedAuto extends OpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56.6903, 5.9674, 90);
    private final Pose tosideflower = poseFactory.of(23.5, 46, 180);
    private final Pose tosideflowerControl1 = poseFactory.of(41.5438, 30.7203, 0);
    private final Pose tosideflowerControl2 = poseFactory.of(28.8918, 36.6076, 0);
    private final Pose sideflowerintakeStart = poseFactory.of(23.5, 46, 180);
    private final Pose sideflowerintake = poseFactory.of(11.1837, 46, 180);
    private final Pose point3 = poseFactory.of(18.5756, 46.0148, -179.885);
    private final Pose sideflowertofarshotStart = poseFactory.of(18.5756, 46.0148, 180);
    private final Pose sideflowertofarshot = poseFactory.of(59.0677, 134.2212, 270);
    private final Pose sideflowertofarshotControl1 = poseFactory.of(33.8207, 102.5859, 0);
    private final Pose sideflowertofarshotControl2 = poseFactory.of(56.6401, 128.1421, 0);
    private final Pose tofarflowerStart = poseFactory.of(59.0677, 134.2212, 270);
    private final Pose tofarflower = poseFactory.of(48.5, 114, 90);
    private final Pose tofarflowerControl1 = poseFactory.of(55.7352, 128.2181, 0);
    private final Pose tofarflowerControl2 = poseFactory.of(53.5787, 117.8013, 0);
    private final Pose farflowerintakeStart = poseFactory.of(48.5, 114, 90);
    private final Pose farflowerintake = poseFactory.of(48.5, 127.3, 90);
    private final Pose backoutoffarflowerStart = poseFactory.of(48.5, 127.3, 90);
    private final Pose backoutoffarflower = poseFactory.of(48.5, 114, 90);
    private final Pose backtofarshotStart = poseFactory.of(48.5, 114, 90);
    private final Pose backtofarshot = poseFactory.of(59.0677, 134.9309, 270);
    private final Pose backtofarshotControl1 = poseFactory.of(51.1956, 119.2585, 0);
    private final Pose backtofarshotControl2 = poseFactory.of(53.5623, 126.7892, 0);
    private final Pose toloadingzoneStart = poseFactory.of(59.0677, 134.9309, 270);
    private final Pose toloadingzone = poseFactory.of(10.7, 101.2, 180);
    private final Pose toloadingzoneControl1 = poseFactory.of(56.6218, 122.5514, 0);
    private final Pose toloadingzoneControl2 = poseFactory.of(19.5374, 111.5341, 0);

    public Path tosideflower() {
        return Paths.curve(start, tosideflowerControl1, tosideflowerControl2, tosideflower).linear(start, tosideflower);
    }

    public Path sideflowerintake() {
        return Paths.line(sideflowerintakeStart, sideflowerintake).linear(sideflowerintakeStart, sideflowerintake);
    }

    public Path path3() {
        return Paths.line(sideflowerintake, point3).reverseTangent();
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

    public Path backtofarshot() {
        return Paths.curve(backtofarshotStart, backtofarshotControl1, backtofarshotControl2, backtofarshot).linear(backtofarshotStart, backtofarshot);
    }

    public Path toloadingzone() {
        return Paths.curve(toloadingzoneStart, toloadingzoneControl1, toloadingzoneControl2, toloadingzone).linear(toloadingzoneStart, toloadingzone);
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, tosideflower()),
                follow(follower, sideflowerintake()),
                follow(follower, path3()),
                follow(follower, sideflowertofarshot()),
                follow(follower, tofarflower()),
                follow(follower, farflowerintake()),
                follow(follower, backoutoffarflower()),
                follow(follower, backtofarshot()),
                follow(follower, toloadingzone())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
    }
}
