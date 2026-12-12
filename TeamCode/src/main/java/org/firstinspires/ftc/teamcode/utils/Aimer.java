package org.firstinspires.ftc.teamcode.utils;

import static org.firstinspires.ftc.teamcode.utils.enums.Alliance.alliance;
import static org.firstinspires.ftc.teamcode.utils.enums.MapZone.BOTTOM;
import static org.firstinspires.ftc.teamcode.utils.enums.MapZone.TOP;
import static org.firstinspires.ftc.teamcode.utils.enums.MapZone.mapZone;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.skeletonarmy.marrow.zones.CircleZone;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.utils.enums.Alliance;
import org.firstinspires.ftc.teamcode.utils.enums.MapZone;

public class Aimer {
    private static final PoseFactory poseFactory = PoseFactory.degrees();
    public static final Pose goalBottom = new Pose(58, 54);
    public static final Pose goalTop = new Pose(58, 84);

    public static final Pose presetBottom = poseFactory.of(60, 17.5, 90);
    public static final Pose presetTop = poseFactory.of(60, 122, 270);

    public static final PolygonZone bottomZone = new PolygonZone(
            new Point(0, 0), new Point(144, 0), new Point(144, 48), new Point(0, 48)
    );
    public static final PolygonZone topZone = new PolygonZone(
            new Point(0, 144), new Point(144, 144), new Point(144, 96), new Point(0, 96)
    );

    public static final PolygonZone bottomShootingZone = new PolygonZone(
            new Point(40, 15), new Point(75, 15), new Point(78, 24), new Point(39, 24)
    );

    public static final PolygonZone topShootingZone = new PolygonZone(
            new Point(42, 126.5), new Point(75, 126.5), new Point(78, 117.5), new Point(39, 117.5)
    );


    public Aimer() {
        if (RobotConfig.currentGoal == null) {
            RobotConfig.currentGoal = goalBottom;
        }
    }

    public double getAngleToTarget(Pose current, Pose target) {
        if (current == null || target == null) return 0.0;

        double dx = target.x() - current.x();
        double dy = target.y() - current.y();
        double fieldAngleRad = Math.atan2(dy, dx);

        // Normalize relative turret angle to [-180, 180] degrees
        return Math.toDegrees(Math.atan2(
                Math.sin(fieldAngleRad - current.heading()),
                Math.cos(fieldAngleRad - current.heading())
        ));
    }

    public static double getDistToTarget(Pose current, Pose target) {
        if (current == null || target == null) return 0.0;
        return Math.hypot(target.x() - current.x(), target.y() - current.y());
    }

    public double getAimAngle(Pose pose) {
        return getAngleToTarget(pose, RobotConfig.currentGoal);
    }

    public double getAimAngle(PolygonZone current, Pose pose) {
        updateCurrentGoal(current);
        return getAimAngle(pose);
    }

    public double getDistToCurrentGoal(Pose pose) {
        return getDistToTarget(pose, RobotConfig.currentGoal);
    }

    public double getTargetVelocity(Pose pose) {
        return 22.00 * getDistToTarget(pose, RobotConfig.currentGoal) + 2200;
    }

    public void updateAimZone(PolygonZone current) {
        if (current.isInside(topZone)) mapZone = TOP;
        else if (current.isInside(bottomZone)) mapZone = BOTTOM;
    }

    public void updateCurrentGoal(PolygonZone current) {
        updateAimZone(current);
        if (mapZone == TOP) {
            RobotConfig.currentGoal = goalTop;
            RobotConfig.currentPreset = presetTop;
        } else {
            RobotConfig.currentGoal = goalBottom;
            RobotConfig.currentPreset = presetBottom;
        }
    }

    public boolean isInShootingZone(PolygonZone current) {
        if (mapZone == BOTTOM) {
            return current.isInside(bottomShootingZone);
        }
        else {
            return current.isInside(topShootingZone);
        }
    }

    public void periodic(PolygonZone current) {
        updateCurrentGoal(current);
    }
}
