package org.firstinspires.ftc.teamcode.paths;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Support1 {
    public Support1() {}
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(64.5, 8.6, 90);
    private final Pose toShootBottom = poseFactory.of(57.2, 16, 90);
    private final Pose toShootTop = poseFactory.of(57.2, 125, 90);
    private final Pose toShootTopCurve = poseFactory.of(80, 70.25, 90);
    private final Pose turnShootTop = poseFactory.of(57.2, 125, 270);
    private final Pose toHomeStart = poseFactory.of(36, 120, 270);
    private final Pose toHome = poseFactory.of(8.7, 116, 0);

    public Path toShootBottom() {
        return Paths.line(start, toShootBottom).linear(start, toShootBottom)
                .with(
                Constants.foresightConfig.maxPathSpeed.at(0.6),
                Constants.foresightConfig.headingDriveRatio.at(0.6)
        );
    }

    public Pose getStartPose() {
        return start;
    }


    public Path toShootTop() {
        return Paths.curve(toShootBottom, toShootTopCurve, toShootTop).linear(toShootBottom, toShootTop)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.7),
                        Constants.foresightConfig.headingDriveRatio.at(0.6)
                );
    }

    public Path toHome() {
        return Paths.line(toHomeStart, toHome).linear(toHomeStart, toHome)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.8),
                        Constants.foresightConfig.headingDriveRatio.at(0.4)
                );
    }

    public Command runPath(Robot r) {
        return sequential(
                follow(r.getFollower(), toShootBottom()),

                r.shootHalf(),

                // Delay path
                waitMs(10000),

                follow(r.getFollower(), toShootTop()),

                hold(r.getFollower(), turnShootTop),

                r.shootHalf(),

                follow(r.getFollower(), toHome()).raceWith(waitMs(500))
        );
    }
}

