package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Scheduler;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "Pedro Diagnostic")
public class Sample extends OpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start =
            poseFactory.of(57.2864, 9.072, 90);

    private final Pose path1 =
            poseFactory.of(41.4212, 36.8576, 180);

    private final ElapsedTime timer = new ElapsedTime();

    private double minimumDistance = Double.POSITIVE_INFINITY;
    private double maximumProgress = 0;

    private double bestX;
    private double bestY;
    private double bestHeading;

    private boolean cutoff = false;
    private boolean reachedParametricEnd = false;

    private String lastMode = "";

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    @Override
    public void init() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void start() {

        timer.reset();
        schedule(follow(follower, path1()));
    }

    @Override
    public void loop() {

        if (!cutoff) {

            follower.update();
            Scheduler.execute();

            Pose current = follower.pose();

            double errorX = path1.x() - current.x();
            double errorY = path1.y() - current.y();

            double distance = Math.hypot(errorX, errorY);

            lastMode = follower.mode().toString();

            if (lastMode.equals("FOLLOW")) {

                maximumProgress = Math.max(
                        maximumProgress,
                        follower.parametricCompletion()
                );

                if (follower.atParametricEnd()) {
                    reachedParametricEnd = true;
                }
            }

            if (distance < minimumDistance) {

                minimumDistance = distance;

                bestX = current.x();
                bestY = current.y();

                bestHeading =
                        Math.toDegrees(current.heading());
            }

            if (timer.seconds() >= 5.0) {

                Scheduler.reset();
                follower.stop();
                follower.update();

                cutoff = true;
            }
        }

        Pose current = follower.pose();

        double errorX = path1.x() - current.x();
        double errorY = path1.y() - current.y();

        double angle = path1.heading() - current.heading();

        double headingError = Math.toDegrees(
                Math.atan2(Math.sin(angle), Math.cos(angle))
        );

        telemetry.addData("MODE BEFORE CUTOFF", lastMode);
        telemetry.addData("CUTOFF", cutoff);

        telemetry.addData("MAX T", "%.4f", maximumProgress);

        telemetry.addData("REACHED PARAMETRIC END",
                reachedParametricEnd);

        if (!cutoff && lastMode.equals("FOLLOW")) {

            telemetry.addData("CURRENT T", "%.4f",
                    follower.parametricCompletion());

            telemetry.addData("REMAINING", "%.3f",
                    follower.remainingDistance());

            telemetry.addData("BUSY", follower.isBusy());
        }

        telemetry.addLine("--- CURRENT ---");

        telemetry.addData("X", "%.3f", current.x());
        telemetry.addData("Y", "%.3f", current.y());

        telemetry.addData("Heading", "%.3f",
                Math.toDegrees(current.heading()));

        telemetry.addLine("--- ERRORS ---");

        telemetry.addData("X Error", "%.3f", errorX);
        telemetry.addData("Y Error", "%.3f", errorY);
        telemetry.addData("Heading Error", "%.3f", headingError);

        telemetry.addData("Distance Error", "%.3f",
                Math.hypot(errorX, errorY));

        telemetry.addLine("--- CLOSEST POINT ---");

        telemetry.addData("Minimum Distance", "%.3f",
                minimumDistance);

        telemetry.addData("Best X", "%.3f", bestX);
        telemetry.addData("Best Y", "%.3f", bestY);
        telemetry.addData("Best Heading", "%.3f", bestHeading);

        telemetry.update();
    }

    @Override
    public void stop() {

        Scheduler.reset();

        if (follower != null) {
            follower.stop();
            follower.update();
        }
    }
}
