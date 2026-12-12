package org.firstinspires.ftc.teamcode.opmodes.tests;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.ivy.Scheduler;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.paths.AutoPaths;
import org.firstinspires.ftc.teamcode.utils.TelemetryHandler;

import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

@NextAutonomous(name = "Auto Test", group = "Tests")
public class AutonomousTest extends NextOpMode {
    private final Robot robot;
    private final AutoPaths autoPaths = new AutoPaths();

    public AutonomousTest(Robot robot) {
        super(robot);
        this.robot = robot;

        robot.getFollower().setPose(AutoPaths.start);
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
        autoPaths.runPath(robot.getFollower(), robot).schedule();
    }

    @Override
    public void periodic() {
        TelemetryHandler
                .log(1, "Pose", robot.getFollower().pose())
                .update();
    }
}
