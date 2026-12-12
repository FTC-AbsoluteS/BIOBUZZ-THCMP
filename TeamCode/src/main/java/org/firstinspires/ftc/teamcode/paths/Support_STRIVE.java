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

public class Support_STRIVE {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(64.5, 133, 90);
    private final Pose toBottom = poseFactory.of(64.5, 15, 90);
    private final Pose toBottomShootStart = poseFactory.of(64.5, 15, 90);
    private final Pose toBottomShoot = poseFactory.of(54.5, 15, 90);
    private final Pose toBottomBackStart = poseFactory.of(54.5, 15, 90);
    private final Pose toBottomBack = poseFactory.of(64.5, 15, 90);
    private final Pose toTopStart = poseFactory.of(64.5, 15, 90);
    private final Pose toTop = poseFactory.of(64.5, 122, 90);
    private final Pose toHomeStart = poseFactory.of(64.5, 122, 0);
    private final Pose toHome = poseFactory.of(8.5, 122, 0);

    public Path toBottom() {
        return Paths.line(start, toBottom).linear(start, toBottom)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.6),
                        Constants.foresightConfig.headingDriveRatio.at(0.6)
                );
    }

    public Path toBottomShoot() {
        return Paths.line(toBottomShootStart, toBottomShoot).linear(toBottomShootStart, toBottomShoot)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.6),
                        Constants.foresightConfig.headingDriveRatio.at(0.6)
                );
    }

    public Path toBottomBack() {
        return Paths.line(toBottomBackStart, toBottomBack).linear(toBottomBackStart, toBottomBack)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.6),
                        Constants.foresightConfig.headingDriveRatio.at(0.6)
                );
    }

    public Path toTop() {
        return Paths.line(toTopStart, toTop).linear(toTopStart, toTop)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.6),
                        Constants.foresightConfig.headingDriveRatio.at(0.6)
                );
    }

    public Path toHome() {
        return Paths.line(toHomeStart, toHome).linear(toHomeStart, toHome)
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
                waitMs(1500),
                follow(r.getFollower(), toBottom()),
                follow(r.getFollower(), toBottomShoot()),
                waitMs(21500),
                r.shootAll(),
                follow(r.getFollower(), toBottomBack()),
                follow(r.getFollower(), toTop()),
                waitMs(2500),
                follow(r.getFollower(), toHome())
        );
    }
}
