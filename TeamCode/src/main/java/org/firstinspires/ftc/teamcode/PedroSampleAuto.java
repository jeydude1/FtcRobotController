package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Minimal Pedro Pathing sample: drive 24 in forward, then 24 in to the left, then hold.
 * Units are inches and radians. Will not run until Constants.algorithm() is filled in
 * from the Foresight Tuner.
 */
@Autonomous(name = "Pedro Sample Auto", group = "Autonomous")
public class PedroSampleAuto extends LinearOpMode {
    @Override
    public void runOpMode() {
        Pose start = new Pose(0, 0, 0);
        Pose first = new Pose(24, 0, 0);
        Pose second = new Pose(24, 24, 0);

        Follower follower = Constants.create(hardwareMap);
        follower.setPose(start);

        Path toFirst = line(start, first).constant(0);
        Path toSecond = line(first, second).constant(0);

        telemetry.addLine("Ready");
        telemetry.update();
        waitForStart();

        Path[] sequence = {toFirst, toSecond};
        for (Path p : sequence) {
            if (!opModeIsActive()) break;
            follower.follow(p);
            while (opModeIsActive() && follower.isBusy()) {
                follower.update();
                Pose pose = follower.pose();
                telemetry.addData("x", pose.x());
                telemetry.addData("y", pose.y());
                telemetry.addData("heading (deg)", Math.toDegrees(pose.heading()));
                telemetry.update();
            }
        }

        // Hold the final pose until the OpMode ends.
        follower.hold(second);
        while (opModeIsActive()) {
            follower.update();
        }
    }
}
