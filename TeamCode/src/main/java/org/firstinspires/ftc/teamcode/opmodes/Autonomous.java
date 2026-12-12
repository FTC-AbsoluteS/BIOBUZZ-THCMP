package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.ivy.Scheduler;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.paths.AutoPaths;
import org.firstinspires.ftc.teamcode.utils.AutonomousHandler;
import org.firstinspires.ftc.teamcode.utils.RobotConfig;
import org.firstinspires.ftc.teamcode.utils.TelemetryHandler;

import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

@NextAutonomous(name = "Autonomous", group = "Game")
public class Autonomous extends NextOpMode {
    private final Robot robot;
    private final AutonomousHandler autoPaths = new AutonomousHandler();

    public Autonomous(Robot robot) {
        super(robot);
        this.robot = robot;

        autoPaths.updateStartPose();
        robot.getFollower().setPose(RobotConfig.currentPose);
        robot.init();
        TelemetryHandler.init(telemetry);
    }

    @Override
    public void disabledPeriodic() {
        TelemetryHandler
                .log("Status", "Ready")
                .log("Pose", robot.getFollower().pose())
                .update();
    }

    @Override
    public void start() {
        autoPaths.runSelectedPath(robot).schedule();
        RobotConfig.lastOpModeWasAuto = true;
    }

    @Override
    public void periodic() {
        RobotConfig.currentPose = robot.getFollower().pose();
        TelemetryHandler
                .update();
    }
}
