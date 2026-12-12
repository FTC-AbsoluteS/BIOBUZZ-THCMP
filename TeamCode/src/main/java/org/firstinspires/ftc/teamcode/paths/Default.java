package org.firstinspires.ftc.teamcode.paths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.pedro.Constants;

//import dev.frozenmilk.util.collections.Cons;

public class Default {
    public Default() {
    }

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(52, 8.6, 90);
    private final Pose toShootBottom = poseFactory.of(57.2, 16.5, 90);
    private final Pose toSlice = poseFactory.of(14.7, 12, -90);
    private final Pose toSliceControl1 = poseFactory.of(31.8078, 19.5345, 0);
    private final Pose toSliceSegment1Start = poseFactory.of(14.7, 11.5, 90);
    private final Pose toSliceSegment1End = poseFactory.of(14.7, 11.5, 270);
    private final Pose toSliceSegment2Start = poseFactory.of(14.7, 11.5, 270);
    private final Pose toSliceSegment2End = poseFactory.of(14.7, 11.5, 270);
    private final Pose toSliceSegment3Start = poseFactory.of(14.7, 11.5, -90);
    private final Pose toSliceSegment3End = poseFactory.of(14.7, 11.5, 270);
    private final Pose sliceStart = poseFactory.of(14.7, 11.5, 270);
    private final Pose slice = poseFactory.of(5.5, 8.8, 270);
    private final Pose sliceBack = poseFactory.of(7, 15, 270);
    private final Pose sliceFull = poseFactory.of(5.5, 7, 270);
    private final Pose toShootTop1Start = poseFactory.of(6.0, 8.5, 270);
    private final Pose toShootTop1 = poseFactory.of(57.2, 124.5, 270);
    private final Pose toShootTop1Control1 = poseFactory.of(35.0706, 53.0074, 0);
    private final Pose toShootTop1Control2 = poseFactory.of(5.7153, 79.0614, 0);
    private final Pose toFlower = poseFactory.of(46.5, 132, 90);
    private final Pose backToFlower = poseFactory.of(46.5, 127, 90);
    private final Pose toFlowerControl1 = poseFactory.of(44.4568, 112.133, 0);
    private final Pose toFlowerSegment1Start = poseFactory.of(46.5, 132, 300);
    private final Pose toFlowerSegment1End = poseFactory.of(46.5, 132, 0);
    private final Pose toFlowerSegment2Start = poseFactory.of(46.5, 132, 0);
    private final Pose toFlowerSegment2End = poseFactory.of(46.5, 132, 90);
    private final Pose toFlowerSegment3Start = poseFactory.of(46.5, 132, 90);
    private final Pose toFlowerSegment3End = poseFactory.of(46.5, 132, 90);
    private final Pose toShootTop2 = poseFactory.of(57.2, 124.5, 270);
    private final Pose toShootTop2Control1 = poseFactory.of(39.5774, 120.742, 0);
    private final Pose toShootTop2Segment1Start = poseFactory.of(55, 125, 90);
    private final Pose toShootTop2Segment1End = poseFactory.of(55, 125, 90);
    private final Pose toShootTop2Segment2Start = poseFactory.of(55, 125, 90);
    private final Pose toShootTop2Segment2End = poseFactory.of(55, 125, 270);
    private final Pose toHomeStart = poseFactory.of(36, 120, 300);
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

    public Path toSlice() {
        return Paths.curve(toShootBottom, toSliceControl1, toSlice).heading(Interpolator.piecewise()
                        .until(0.5, Interpolator.linear(toSliceSegment1Start, toSliceSegment1End))
                        .until(0.75, Interpolator.linear(toSliceSegment2Start, toSliceSegment2End))
                        .until(1, Interpolator.linear(toSliceSegment3Start, toSliceSegment3End)))
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.8),
                        Constants.foresightConfig.headingDriveRatio.at(0.8)
                );
    }

    public Path slice() {
        return Paths.line(sliceStart, slice).linear(sliceStart, slice).with(
                Constants.foresightConfig.maxPathSpeed.at(0.5),
                Constants.foresightConfig.headingDriveRatio.at(0.98)
        );
    }

    public Path sliceBack() {
        return Paths.line(slice, sliceBack).linear(slice, sliceBack).with(
                Constants.foresightConfig.maxPathSpeed.at(0.7),
                Constants.foresightConfig.headingDriveRatio.at(0.98)
        );
    }
    public Path sliceFull() {
        return Paths.line(sliceBack, sliceFull).linear(sliceBack, sliceFull).with(
                Constants.foresightConfig.maxPathSpeed.at(0.5),
                Constants.foresightConfig.headingDriveRatio.at(0.98)
        );
    }


    public Path toShootTop1() {
        return Paths.curve(toShootTop1Start, toShootTop1Control1, toShootTop1Control2, toShootTop1).linear(toShootTop1Start, toShootTop1)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.8),
                        Constants.foresightConfig.headingDriveRatio.at(0.8)
                );
    }

    public Path toFlower() {
        return Paths.curve(toShootTop1, toFlowerControl1, toFlower).heading(Interpolator.piecewise()
                        .until(0.1023, Interpolator.linear(toFlowerSegment1Start, toFlowerSegment1End))
                        .until(0.5512, Interpolator.linear(toFlowerSegment2Start, toFlowerSegment2End))
                        .until(1, Interpolator.linear(toFlowerSegment3Start, toFlowerSegment3End)))
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.4),
                        Constants.foresightConfig.headingDriveRatio.at(0.8)
                );
    }

    public Path toFlowerA() {
        return Paths.line(toFlower, backToFlower).linear(toFlower, backToFlower)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.4),
                        Constants.foresightConfig.headingDriveRatio.at(0.8)
                );
    }

    public Path toFlowerB() {
        return Paths.line(backToFlower, toFlower).linear(backToFlower, toFlower)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.4),
                        Constants.foresightConfig.headingDriveRatio.at(0.8)
                );
    }

    public Path toShootTop2() {
        return Paths.curve(toFlower, toShootTop2Control1, toShootTop2).heading(Interpolator.piecewise()
                        .until(0.8224, Interpolator.linear(toShootTop2Segment1Start, toShootTop2Segment1End))
                        .until(1, Interpolator.linear(toShootTop2Segment2Start, toShootTop2Segment2End)))
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.7),
                        Constants.foresightConfig.headingDriveRatio.at(0.9)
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

                r.shootAll(),

                follow(r.getFollower(), toSlice()),

                parallel(
                        instant(r::intake),
                        follow(r.getFollower(), slice()).raceWith(waitMs(1500)),
                        waitMs(600)
                ),


                follow(r.getFollower(), sliceBack()).raceWith(waitMs(300)),

                parallel(
                        follow(r.getFollower(), sliceFull()).raceWith(waitMs(300)),
                        waitMs(500)
                ),

                parallel(
                        instant(r::feed),
                        r.preSpin(),
                        follow(r.getFollower(), toShootTop1())
                ),

                parallel(
                        instant(r::stopIntake),
                        instant(r::downFlower),
                        waitMs(50)
                ),

                r.shootAll(),

                parallel(
                        follow(r.getFollower(), toFlower()).raceWith(waitMs(1800)),
                        instant(r::intake),
                        r.preSpin()
                ),

                follow(r.getFollower(), toFlowerA()),
                follow(r.getFollower(), toFlowerB()).raceWith(waitMs(750)),
                waitMs(350),

                parallel(
                        r.preSpin(),
                        follow(r.getFollower(), toShootTop2())
                ),

                waitMs(200),
                instant(r::stopIntake),
                r.shootAll(),

                follow(r.getFollower(), toHome()).raceWith(waitMs(600)),
                instant(r::upFlower)
        );
    }
}

