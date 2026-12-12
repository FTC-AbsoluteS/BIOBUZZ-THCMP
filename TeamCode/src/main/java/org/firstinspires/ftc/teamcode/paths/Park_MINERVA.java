package org.firstinspires.ftc.teamcode.paths;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Park_MINERVA {
    public Park_MINERVA() {}
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(8.8, 88, 0);
    private final Pose toHome = poseFactory.of(8.8, 100, 0);

    public Path toHome() {
        return Paths.line(start, toHome).linear(start, toHome)
                .with(
                Constants.foresightConfig.maxPathSpeed.at(0.6),
                Constants.foresightConfig.headingDriveRatio.at(0.6)
        );
    }

    public Pose getStartPose() {
        return start;
    }

    public Command runPath(Robot r) {
        return sequential(
                follow(r.getFollower(), toHome()).raceWith(waitMs(500))
        );
    }
}

