package org.firstinspires.ftc.teamcode.paths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;
import static com.pedropathing.api.Paths.through;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.utils.enums.Alliance;

public class AutoPaths {
    private static final PoseFactory poseFactory = PoseFactory.degrees();

    public void mirrorPose(Alliance alliance) {
        if (alliance == Alliance.RED) {
            poseFactory.mirrorX(72.0);
            poseFactory.mirrorY(72.0);
        }
    }


    public static final Pose start = poseFactory.of(62, 7.2, 180);
    private final Pose toLine = poseFactory.of(18.5, 13.5, 260);
    private final Pose toLineControl1 = poseFactory.of(67, 16, 0);
    private final Pose toLineControl2 = poseFactory.of(37.332, 20, 0);
    private final Pose lineSliceStart = poseFactory.of(18.5, 13.5, 260);
    private final Pose lineSliceControl1 = poseFactory.of(12.2, 11, 0);
    private final Pose lineSlice = poseFactory.of(5, 10.8, 265);
    private final Pose path1 = poseFactory.of(9, 7.2, 185);
    private final Pose path1Control1 = poseFactory.of(35, 8, 0);
    private final Pose point2Start = poseFactory.of(9, 7.2, 180);
    private final Pose point2 = poseFactory.of(47, 120, 90);
    private final Pose point2Control1 = poseFactory.of(30.4, 24.6, 0);
    private final Pose point2Control2 = poseFactory.of(20.5, 110.5, 0);
    private final Pose point3Start = poseFactory.of(47, 120, 90);
    private final Pose point3 = poseFactory.of(47, 127.5, 90);
    private final Pose point4Start = poseFactory.of(47, 127.5, 90);
    private final Pose point4 = poseFactory.of(10, 118, 0);
    private final Pose point4Control1 = poseFactory.of(46.6, 113, 0);
    private final Pose collectflower = poseFactory.of(50, 125, 90);
    private final Pose collectflower2 = poseFactory.of(44, 125, 90);

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1).with(
                Constants.foresightConfig.maxPathSpeed.at(0.55)
        );
    }


    public Path toLine() {
        return Paths.curve(start, toLineControl1, toLine).linear(start, toLine).with(
                Constants.foresightConfig.maxPathSpeed.at(0.8)
        );
    }

    public Path lineSlice() {
        return Paths.curve(lineSliceStart, lineSliceControl1, lineSlice).linear(lineSliceStart, lineSlice).with(
                Constants.foresightConfig.maxPathSpeed.at(0.6)
        );
    }

    public Path path2() {
        return Paths.curve(lineSlice, point2Control1, point2Control2, point2).linear(lineSlice, point2).with(
                Constants.foresightConfig.maxPathSpeed.at(1.0)
        );
    }

    public Path path3a() {
        return Paths.line(point3Start, point3).linear(point3Start, point3).with(
                Constants.foresightConfig.timeoutConstraint.at(1.0)
        );
    }

    public Path path3b() {
        return Paths.line(point3, point3Start).linear(point3, point3Start).with(
                Constants.foresightConfig.timeoutConstraint.at(1.0)
        );
    }

    public Path path3c() {
        return Paths.line(point3Start, point3).linear(point3Start, point3).with(
                Constants.foresightConfig.timeoutConstraint.at(2.5)
        );
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4).with(
                Constants.foresightConfig.maxPathSpeed.at(1.0)
        );
    }

    public Path collectflower() {
        return Paths.line(point2, collectflower).linear(point2, collectflower).with(
                Constants.foresightConfig.maxPathSpeed.at(0.5));
    }

    public Path collectflower2() {
        return Paths.line(collectflower, collectflower2).constant(collectflower2).with(
                Constants.foresightConfig.maxPathSpeed.at(0.25));
    }

    public Command runPath(Follower f, Robot robot) {
        return sequential(
//                waitMs(3000),
                follow(f, toLine()),
                waitMs(50),
                instant(robot::intake),
                follow(f, lineSlice()).raceWith(waitMs(3500)),
                waitMs(250),
                instant(robot::stopIntake),
                follow(f, path2()),
//                instant(robot::outtake),
                instant(robot::downFlower),
                waitMs(500),
                instant(robot::intake),
                follow(f, collectflower()),
                waitMs(200),
                follow(f, collectflower2()),
                waitMs(2000),
                instant(robot::stopIntake)
        );
    }
}